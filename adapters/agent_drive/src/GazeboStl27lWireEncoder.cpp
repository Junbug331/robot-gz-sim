#include "gazebo_sim/GazeboStl27lWireEncoder.h"

#include "stl27l_parse.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace agent_drive::gazebo_sim
{

namespace
{

constexpr double  kRadToDeg     = 180.0 / M_PI;
constexpr uint8_t kHeader       = 0x54;
constexpr uint8_t kVerLen       = 0x2C;
constexpr double  kWrapGuardDeg = 180.0;

double deviceDegOfBearing(double bearing_rad)
{
    double device_deg = std::fmod(-bearing_rad * kRadToDeg, 360.0);
    if (device_deg < 0.0) device_deg += 360.0;
    if (device_deg >= 360.0) device_deg -= 360.0;
    return device_deg;
}

uint16_t hundredths(double device_deg)
{
    long value = std::lround(device_deg * 100.0) % 36000;
    if (value < 0) value += 36000;
    return static_cast<uint16_t>(value);
}

void putU16(std::vector<uint8_t> &out, uint16_t value)
{
    out.push_back(static_cast<uint8_t>(value & 0xFFu));
    out.push_back(static_cast<uint8_t>(value >> 8));
}

double decodedDeg(uint16_t start, uint16_t end, std::size_t k)
{
    lidar::stl27l::Frame frame;
    frame.start_angle_deg = start / 100.0;
    frame.end_angle_deg   = end / 100.0;
    return lidar::stl27l::pointAngleDeg(frame, k);
}

double frameError(uint16_t start, uint16_t end, const double *intended_deg, std::size_t count)
{
    double worst = 0.0;
    for (std::size_t k = 0; k < count; ++k)
    {
        const double decoded = decodedDeg(start, end, k);
        if (k > 0)
        {
            const bool intended_wrap = intended_deg[k - 1] - intended_deg[k] > kWrapGuardDeg;
            const bool decoded_wrap  = decodedDeg(start, end, k - 1) - decoded > kWrapGuardDeg;
            if (intended_wrap != decoded_wrap) return std::numeric_limits<double>::infinity();
        }
        worst = std::max(worst, std::abs(std::remainder(decoded - intended_deg[k], 360.0)));
    }
    return worst;
}

}  // namespace

uint8_t GazeboStl27lWireEncoder::crc8(const uint8_t *bytes, std::size_t count)
{
    uint8_t crc = 0x00;
    for (std::size_t i = 0; i < count; ++i)
    {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc & 0x80u) ? static_cast<uint8_t>((crc << 1) ^ 0x4Du) : static_cast<uint8_t>(crc << 1);
    }
    return crc;
}

std::optional<std::vector<uint8_t>> GazeboStl27lWireEncoder::encodeTurn(const gazebo_sim_link::LidarScanMsg &scan,
                                                                        int64_t last_beam_mono_ns,
                                                                        GazeboStl27lTurnReport &report,
                                                                        std::string &refusal)
{
    report                  = {};
    const std::size_t beams = scan.ranges_m.size();
    if (beams < kPointsPerFrame)
    {
        refusal = "count=" + std::to_string(beams) + " is fewer than one 12-point frame";
        return std::nullopt;
    }
    if (!std::isfinite(scan.angle_min_rad) || !std::isfinite(scan.angle_increment_rad) ||
        !(scan.angle_increment_rad > 0.0f) || (scan.sweep_direction != 1 && scan.sweep_direction != -1))
    {
        refusal = "angle_min_rad=" + std::to_string(scan.angle_min_rad) +
                  " angle_increment_rad=" + std::to_string(scan.angle_increment_rad) +
                  " sweep_direction=" + std::to_string(scan.sweep_direction) + ": invalid scan geometry";
        return std::nullopt;
    }
    if (scan.scan_end_ns <= scan.scan_start_ns)
    {
        refusal = "scan_end_ns=" + std::to_string(scan.scan_end_ns) +
                  " <= scan_start_ns=" + std::to_string(scan.scan_start_ns) + ": no positive scan span";
        return std::nullopt;
    }
    if (!scan.intensities.empty() && scan.intensities.size() != beams)
    {
        refusal = "intensity_count=" + std::to_string(scan.intensities.size()) + " differs from count=" +
                  std::to_string(beams);
        return std::nullopt;
    }
    if (!scan.beam_time_offset_us.empty() && scan.beam_time_offset_us.size() != beams)
    {
        refusal = "offset_count=" + std::to_string(scan.beam_time_offset_us.size()) + " differs from count=" +
                  std::to_string(beams);
        return std::nullopt;
    }

    const double signed_step_rad = static_cast<double>(scan.sweep_direction) * scan.angle_increment_rad;
    const double step_deg        = -signed_step_rad * kRadToDeg;
    if (!(step_deg > 0.0))
    {
        refusal = "sweep_direction=" + std::to_string(scan.sweep_direction) +
                  ": STL-27L wire requires clockwise sweep (sweep_direction=-1)";
        return std::nullopt;
    }

    const double span_ns       = static_cast<double>(scan.scan_end_ns - scan.scan_start_ns);
    const double increment_ns  = span_ns / static_cast<double>(beams - 1);
    const double scan_period_s = (increment_ns * 1e-9) * (360.0 / step_deg);
    if (!std::isfinite(scan_period_s) || !(scan_period_s > 0.0))
    {
        refusal = "derived scan_period_s=" + std::to_string(scan_period_s) + " is not positive";
        return std::nullopt;
    }

    const auto deviceDeg = [&](std::size_t i) {
        return deviceDegOfBearing(static_cast<double>(scan.angle_min_rad) + static_cast<double>(i) * signed_step_rad);
    };
    const auto beamNs = [&](std::size_t i) -> int64_t {
        if (!scan.beam_time_offset_us.empty() && i < beams)
            return scan.scan_start_ns + static_cast<int64_t>(scan.beam_time_offset_us[i]) * 1000LL;
        return last_beam_mono_ns -
               std::llround((static_cast<double>(beams - 1) - static_cast<double>(i)) * increment_ns);
    };

    const double      step_delta_deg   = opened_ ? std::abs(step_deg - prev_step_deg_) : 0.0;
    const bool        fixed_grid_check = prev_fixed_grid_ && step_delta_deg <= 1e-9;
    const std::size_t skip             = opened_ ? placeholder_deg_.size() : 1u;
    for (std::size_t j = 0; j < skip && opened_; ++j)
    {
        const double grid_tol_deg = fixed_grid_check ? 1e-6 : (5e-5 + static_cast<double>(j) * step_delta_deg);
        const double diff_deg     = std::abs(std::remainder(placeholder_deg_[j] - deviceDeg(j), 360.0));
        if (diff_deg > grid_tol_deg) report.grid_changed = true;
        const float range = scan.ranges_m[j];
        if (std::isfinite(range) && range > 0.0f) ++report.placeholder_returns;
    }

    std::vector<Point> points;
    points.reserve(beams + kPointsPerFrame);
    for (std::size_t i = skip; i < beams; ++i)
    {
        Point point;
        point.device_deg  = deviceDeg(i);
        const float range = scan.ranges_m[i];
        if (std::isfinite(range) && range > 0.0f)
        {
            const long range_mm = std::lround(static_cast<double>(range) * 1000.0);
            if (range_mm > 0xFFFF)
                ++report.ranges_out_of_wire;
            else
                point.distance_mm = static_cast<uint16_t>(range_mm);
        }
        if (!scan.intensities.empty())
        {
            const float value = scan.intensities[i];
            point.intensity =
                std::isfinite(value) ? static_cast<uint8_t>(std::clamp(std::lround(value), 0L, 255L)) : 0u;
        }
        point.mono_ns = beamNs(i);
        points.push_back(point);
    }

    // Close the trailing 12-point packet past the 360/0 wrap so SweepAssembler closes this turn on its own bytes.
    const std::size_t after_real     = points.size() % kPointsPerFrame;
    const std::size_t placeholders   = kPointsPerFrame - after_real;
    const bool        is_fixed_grid  = std::abs(static_cast<double>(beams) * step_deg - 360.0) <= 5e-5;
    const double      next_start_deg = is_fixed_grid
                                           ? deviceDeg(0)
                                           : std::max(0.0, deviceDeg(0) + static_cast<double>(beams) * step_deg - 360.0);
    placeholder_deg_.clear();
    for (std::size_t j = 0; j < placeholders; ++j)
    {
        Point point;
        if (is_fixed_grid)
        {
            point.device_deg = deviceDeg(j);
        }
        else
        {
            double deg = std::fmod(next_start_deg + static_cast<double>(j) * step_deg, 360.0);
            if (deg < 0.0) deg += 360.0;
            point.device_deg = deg;
        }
        point.mono_ns = last_beam_mono_ns + std::llround(static_cast<double>(j + 1) * increment_ns);
        points.push_back(point);
        placeholder_deg_.push_back(point.device_deg);
    }
    opened_          = true;
    prev_fixed_grid_ = is_fixed_grid;
    prev_step_deg_   = step_deg;

    const uint16_t speed_deg_s =
        static_cast<uint16_t>(std::clamp(std::lround(360.0 / scan_period_s), 0L, 0xFFFFL));
    std::vector<uint8_t> bytes;
    bytes.reserve(points.size() / kPointsPerFrame * kFrameBytes);
    for (std::size_t first = 0; first < points.size(); first += kPointsPerFrame)
        if (!appendFrame(points.data() + first, speed_deg_s, bytes)) ++report.frames_with_wrap_moved;

    report.frames            = points.size() / kPointsPerFrame;
    report.beams_sent        = points.size() - placeholders;
    report.placeholders_sent = placeholders;
    return bytes;
}

bool GazeboStl27lWireEncoder::appendFrame(const Point *points, uint16_t speed_deg_s, std::vector<uint8_t> &out) const
{
    double intended_deg[kPointsPerFrame];
    for (std::size_t k = 0; k < kPointsPerFrame; ++k) intended_deg[k] = points[k].device_deg;

    const uint16_t rounded_start = hundredths(points[0].device_deg);
    const uint16_t rounded_end   = hundredths(points[kPointsPerFrame - 1].device_deg);
    uint16_t       start         = rounded_start;
    uint16_t       end           = rounded_end;
    double         best          = frameError(start, end, intended_deg, kPointsPerFrame);
    for (int start_step = -1; start_step <= 1 && best > 0.0; ++start_step)
        for (int end_step = -1; end_step <= 1; ++end_step)
        {
            const auto   candidate_start = static_cast<uint16_t>((rounded_start + 36000 + start_step) % 36000);
            const auto   candidate_end   = static_cast<uint16_t>((rounded_end + 36000 + end_step) % 36000);
            const double error           = frameError(candidate_start, candidate_end, intended_deg, kPointsPerFrame);
            if (error < best)
            {
                best  = error;
                start = candidate_start;
                end   = candidate_end;
            }
        }

    const std::size_t at = out.size();
    out.push_back(kHeader);
    out.push_back(kVerLen);
    putU16(out, speed_deg_s);
    putU16(out, start);
    for (std::size_t k = 0; k < kPointsPerFrame; ++k)
    {
        putU16(out, points[k].distance_mm);
        out.push_back(points[k].intensity);
    }
    putU16(out, end);
    const int64_t last_ms = points[kPointsPerFrame - 1].mono_ns / 1000000LL;
    putU16(out, static_cast<uint16_t>(((last_ms % kTimestampWrapMs) + kTimestampWrapMs) % kTimestampWrapMs));
    out.push_back(crc8(out.data() + at, kFrameBytes - 1));
    return std::isfinite(best);
}

}  // namespace agent_drive::gazebo_sim

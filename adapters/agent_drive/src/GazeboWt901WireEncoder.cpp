#include "gazebo_sim/GazeboWt901WireEncoder.h"

#include <algorithm>
#include <cmath>

namespace agent_drive::gazebo_sim
{

namespace
{

constexpr uint8_t kHeader             = 0x55;
constexpr uint8_t kAcceleration       = 0x51;
constexpr uint8_t kAngularVelocity    = 0x52;
constexpr uint8_t kAngles             = 0x53;
constexpr double  kRadToDeg           = 180.0 / M_PI;
constexpr double  kAccelFullScaleMps2 = 16.0 * 9.81;
constexpr double  kGyroFullScaleDegps = 2000.0;
constexpr double  kAngleFullScaleDeg  = 180.0;
constexpr double  kRawFullScale       = 32768.0;

int16_t toRaw(double value, double full_scale, GazeboWt901WireCounts &counts)
{
    const double raw = std::round(value / full_scale * kRawFullScale);
    if (!std::isfinite(raw))
    {
        ++counts.clamped_values;
        return 0;
    }
    if (raw > 32767.0 || raw < -32768.0) ++counts.clamped_values;
    return static_cast<int16_t>(std::clamp(raw, -32768.0, 32767.0));
}

int16_t angleRaw(double angle_deg)
{
    long raw = std::lround(angle_deg / kAngleFullScaleDeg * kRawFullScale);
    if (raw >= 32768) raw -= 65536;
    if (raw < -32768) raw += 65536;
    return static_cast<int16_t>(raw);
}

void appendPacket(uint8_t id, const std::array<int16_t, 4> &values, std::vector<uint8_t> &out,
                  GazeboWt901WireCounts &counts)
{
    uint8_t sum = static_cast<uint8_t>(kHeader + id);
    out.push_back(kHeader);
    out.push_back(id);
    for (const int16_t value : values)
    {
        const auto bits = static_cast<uint16_t>(value);
        const auto low  = static_cast<uint8_t>(bits & 0xFFu);
        const auto high = static_cast<uint8_t>(bits >> 8);
        out.push_back(low);
        out.push_back(high);
        sum = static_cast<uint8_t>(sum + low + high);
    }
    out.push_back(sum);
    ++counts.packets;
}

}  // namespace

GazeboWt901EulerDeg wt901EulerOfQuatXyzw(const std::array<double, 4> &q_xyzw)
{
    const double norm = std::sqrt(q_xyzw[0] * q_xyzw[0] + q_xyzw[1] * q_xyzw[1] + q_xyzw[2] * q_xyzw[2] +
                                  q_xyzw[3] * q_xyzw[3]);
    if (!(norm > 0.0) || !std::isfinite(norm)) return {};
    const double x = q_xyzw[0] / norm;
    const double y = q_xyzw[1] / norm;
    const double z = q_xyzw[2] / norm;
    const double w = q_xyzw[3] / norm;
    GazeboWt901EulerDeg euler;
    euler.roll  = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)) * kRadToDeg;
    euler.pitch = std::asin(std::clamp(2.0 * (w * y - z * x), -1.0, 1.0)) * kRadToDeg;
    euler.yaw   = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)) * kRadToDeg;
    return euler;
}

std::vector<uint8_t> encodeWt901Sample(const gazebo_sim_link::ImuSampleMsg &sample, GazeboWt901WireCounts &counts)
{
    constexpr int16_t    kTemperatureRaw = 0;
    std::vector<uint8_t> bytes;
    bytes.reserve(33);
    appendPacket(kAcceleration,
                 {toRaw(sample.accel_mps2[0], kAccelFullScaleMps2, counts),
                  toRaw(sample.accel_mps2[1], kAccelFullScaleMps2, counts),
                  toRaw(sample.accel_mps2[2], kAccelFullScaleMps2, counts), kTemperatureRaw},
                 bytes, counts);
    appendPacket(kAngularVelocity,
                 {toRaw(sample.gyro_rad_s[0] * kRadToDeg, kGyroFullScaleDegps, counts),
                  toRaw(sample.gyro_rad_s[1] * kRadToDeg, kGyroFullScaleDegps, counts),
                  toRaw(sample.gyro_rad_s[2] * kRadToDeg, kGyroFullScaleDegps, counts), kTemperatureRaw},
                 bytes, counts);
    if (sample.flags & gazebo_sim_link::kImuFlagOrientationValid)
    {
        const GazeboWt901EulerDeg euler = wt901EulerOfQuatXyzw(sample.quat_xyzw);
        appendPacket(kAngles, {angleRaw(euler.roll), angleRaw(euler.pitch), angleRaw(euler.yaw), kTemperatureRaw},
                     bytes, counts);
    }
    return bytes;
}

}  // namespace agent_drive::gazebo_sim

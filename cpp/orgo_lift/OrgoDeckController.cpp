#include "OrgoDeckController.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace gazebo_sim
{
namespace
{
constexpr double kToleranceM                   = OrgoDeckController::kTolerancePulses / OrgoDeckController::kPulsesPerM;
constexpr double kStopDistanceM                = 300.0 / OrgoDeckController::kPulsesPerM;
constexpr double kFloatBoundaryEpsM            = 1e-12;
constexpr int16_t kUpCurrentPerChannelCounts   = 118;   // half of ~235 no-load raw sum (10 mA/count)
constexpr int16_t kDownCurrentPerChannelCounts = 152;   // half of ~305 no-load raw sum (10 mA/count)

uint8_t limitSwitchWord(int16_t pulses)
{
    if (pulses <= OrgoDeckController::kTolerancePulses) return 2;
    if (pulses >= OrgoDeckController::kTravelPulses - OrgoDeckController::kTolerancePulses) return 4;
    return 1;
}

can_frame reply(const can_frame &request, bool ack)
{
    can_frame frame{};
    frame.can_id  = 0x587;
    frame.can_dlc = 8;
    frame.data[0] = ack ? 0x60 : 0x43;
    frame.data[1] = request.data[1];
    frame.data[2] = 0x27;
    frame.data[3] = request.data[3];
    return frame;
}

void encodePair(can_frame &frame, int16_t count)
{
    const auto bits = static_cast<uint16_t>(count);
    frame.data[4] = frame.data[6] = bits & 0xff;
    frame.data[5] = frame.data[7] = bits >> 8;
}
}// namespace

OrgoDeckController::OrgoDeckController(uint8_t alarm)
    : OrgoDeckController(Config{alarm, kDefaultUpSpeedMps, kDefaultDownSpeedMps})
{
}

OrgoDeckController::OrgoDeckController(const Config &config)
    : alarm_(config.alarm),
      up_speed_mps_(std::isfinite(config.up_speed_mps) && config.up_speed_mps > 0.0 ? config.up_speed_mps
                                                                                   : kDefaultUpSpeedMps),
      down_speed_mps_(std::isfinite(config.down_speed_mps) && config.down_speed_mps > 0.0 ? config.down_speed_mps
                                                                                          : kDefaultDownSpeedMps)
{
}

int16_t OrgoDeckController::quantizePulses(double measured_m)
{
    const double clamped = std::clamp(measured_m * kPulsesPerM,
                                      static_cast<double>(std::numeric_limits<int16_t>::min()),
                                      static_cast<double>(std::numeric_limits<int16_t>::max()));
    return static_cast<int16_t>(std::lround(clamped));
}

const char *OrgoDeckController::phaseName(Phase phase)
{
    switch (phase)
    {
    case Phase::Idle: return "idle";
    case Phase::Travel: return "travel";
    case Phase::HomeUp: return "home_up";
    case Phase::HomeDown: return "home_down";
    case Phase::Braking: return "braking";
    case Phase::Emergency: return "emergency";
    }
    return "unknown";
}

const char *OrgoDeckController::motionDropReason(bool require_origin) const
{
    if (alarm_ != 0) return "alarm";
    if (phase_ != Phase::Idle) return "not_idle";
    if (require_origin && !homed_) return "no_origin";
    return nullptr;
}

void OrgoDeckController::move(Phase phase, double target_m, int direction)
{
    phase_     = phase;
    target_m_  = target_m;
    direction_ = direction;
}

void OrgoDeckController::halt()
{
    direction_ = 0;
    if (phase_ != Phase::Emergency) phase_ = Phase::Idle;
}

std::optional<can_frame> OrgoDeckController::handle(const can_frame &request, double measured_m)
{
    const auto &d = request.data;
    if (request.can_id != 0x607 || request.can_dlc != 8 || d[2] != 0x27)
    {
        const char *reason = request.can_id != 0x607 ? "unexpected_id"
                             : request.can_dlc != 8  ? "unexpected_len"
                                                     : "unexpected_index_hi";
        spdlog::warn("[Gazebo/OrgoDeck] frame rejected: id=0x{:x} len={} cmd=0x{:02x} index=0x{:02x}{:02x} sub=0x{:02x} reason={}",
                     request.can_id, request.can_dlc, d[0], d[2], d[1], d[3], reason);
        return std::nullopt;
    }
    if (!std::isfinite(measured_m))
    {
        spdlog::warn("[Gazebo/OrgoDeck] frame rejected: id=0x{:x} len={} cmd=0x{:02x} index=0x{:02x}{:02x} sub=0x{:02x} measured_m={} reason=non_finite_position",
                     request.can_id, request.can_dlc, d[0], d[2], d[1], d[3], measured_m);
        return std::nullopt;
    }

    if (d[0] == 0x40)
    {
        auto frame = reply(request, false);
        if (d[1] == 0x10 && d[3] == 0)
        {
            const bool homing = phase_ == Phase::HomeUp || phase_ == Phase::HomeDown;
            frame.data[4]     = homed_ ? 0xf0 : (homing ? 0x0f : 0);
            if (phase_ == Phase::Emergency) frame.data[5] = 0x10;
            else if (direction_ > 0) frame.data[5] = 2;
            else if (direction_ < 0) frame.data[5] = 1;
            const int16_t pulses = quantizePulses(measured_m);
            const uint8_t pos    = limitSwitchWord(pulses);
            frame.data[6] = frame.data[7] = pos;
        }
        else if (d[1] == 0x11 && d[3] == 2)
        {
            encodePair(frame, quantizePulses(measured_m));
        }
        else if (d[1] == 0x11 && d[3] == 1)
        {
            // Equal split of upstream no-load raw sum (~235 UP / ~305 DOWN, 10 mA per count).
            if (direction_ > 0) encodePair(frame, kUpCurrentPerChannelCounts);
            else if (direction_ < 0) encodePair(frame, kDownCurrentPerChannelCounts);
        }
        else if (d[1] == 0x10 && d[3] == 1)
        {
            frame.data[6] = alarm_ != 0;
            frame.data[7] = alarm_;
        }
        else
        {
            spdlog::warn("[Gazebo/OrgoDeck] frame rejected: id=0x{:x} len={} cmd=0x{:02x} index=0x{:02x}{:02x} sub=0x{:02x} reason=unknown_query",
                         request.can_id, request.can_dlc, d[0], d[2], d[1], d[3]);
            return std::nullopt;
        }
        return frame;
    }

    if (d[0] != 0x23 || d[1] != 0)
    {
        const char *reason = d[0] != 0x23 ? "unsupported_cmd" : "unsupported_write_index";
        spdlog::warn("[Gazebo/OrgoDeck] frame rejected: id=0x{:x} len={} cmd=0x{:02x} index=0x{:02x}{:02x} sub=0x{:02x} reason={}",
                     request.can_id, request.can_dlc, d[0], d[2], d[1], d[3], reason);
        return std::nullopt;
    }
    if (d[3] == 2)
    {
        if (d[6] != 0 || d[7] != 0)
        {
            spdlog::warn("[Gazebo/OrgoDeck] frame rejected: id=0x{:x} len={} index=0x{:02x}{:02x} sub=0x{:02x} bytes={:02x} {:02x} {:02x} {:02x} reason=unexpected_move_padding",
                         request.can_id, request.can_dlc, d[2], d[1], d[3], d[4], d[5], d[6], d[7]);
            return std::nullopt;
        }
        const int raw_pulses = d[4] + 256 * d[5];
        if (const char *why = motionDropReason(/*require_origin=*/true))
        {
            spdlog::warn("[Gazebo/OrgoDeck] motion command dropped: cmd=move_to reason={} homed={} alarm={} phase={} target_pulses={} height_m={:.5f}",
                         why, homed_, alarm_, phaseName(phase_), raw_pulses, measured_m);
        }
        else
        {
            const int target_pulses   = std::min(kTravelPulses, raw_pulses);
            const double target       = target_pulses / kPulsesPerM;
            const int measured_pulses = static_cast<int>(quantizePulses(measured_m));
            if (std::abs(target_pulses - measured_pulses) <= kTolerancePulses)
            {
                spdlog::info("[Gazebo/OrgoDeck] motion command already at target: cmd=move_to target_pulses={} measured_pulses={} height_m={:.5f}",
                             target_pulses, measured_pulses, measured_m);
                halt();
            }
            else
            {
                spdlog::info("[Gazebo/OrgoDeck] motion command accepted: cmd=move_to target_pulses={} target_m={:.5f} height_m={:.5f}",
                             raw_pulses, target, measured_m);
                move(Phase::Travel, target, target >= measured_m ? 1 : -1);
            }
        }
    }
    else if (d[3] != 0)
    {
        spdlog::warn("[Gazebo/OrgoDeck] frame rejected: id=0x{:x} len={} index=0x{:02x}{:02x} sub=0x{:02x} bytes={:02x} {:02x} {:02x} {:02x} reason=unsupported_sub",
                     request.can_id, request.can_dlc, d[2], d[1], d[3], d[4], d[5], d[6], d[7]);
        return std::nullopt;
    }
    else if (d[4] == 0xaa)
    {
        spdlog::warn("[Gazebo/OrgoDeck] phase change: {} -> emergency trigger=emg height_m={:.5f}",
                     phaseName(phase_), measured_m);
        move(Phase::Emergency, measured_m, 0);
    }
    else if (d[4] != 0)
    {
        spdlog::warn("[Gazebo/OrgoDeck] frame rejected: id=0x{:x} len={} index=0x{:02x}{:02x} sub=0x{:02x} bytes={:02x} {:02x} {:02x} {:02x} reason=unsupported_emg_byte",
                     request.can_id, request.can_dlc, d[2], d[1], d[3], d[4], d[5], d[6], d[7]);
        return std::nullopt;
    }
    else if (d[5] == 0 && d[6] == 0 && d[7] == 0)
    {
        if (direction_ && phase_ != Phase::Braking)
        {
            const double brake_target = std::clamp(measured_m + direction_ * kStopDistanceM, 0.0, kTravelM);
            spdlog::info("[Gazebo/OrgoDeck] phase change: {} -> braking trigger=stop height_m={:.5f} target_m={:.5f}",
                         phaseName(phase_), measured_m, brake_target);
            move(Phase::Braking, brake_target, direction_);
        }
        else
        {
            spdlog::info("[Gazebo/OrgoDeck] stop ignored: phase={} height_m={:.5f}", phaseName(phase_), measured_m);
        }
    }
    else if (d[5] == 0 && d[6] == 0x10 && d[7] == 0)
    {
        if (phase_ == Phase::Emergency)
        {
            spdlog::info("[Gazebo/OrgoDeck] phase change: emergency -> idle trigger=release_emg height_m={:.5f}", measured_m);
            move(Phase::Idle, measured_m, 0);
        }
        else
        {
            spdlog::info("[Gazebo/OrgoDeck] release_emg ignored: phase={} height_m={:.5f}", phaseName(phase_), measured_m);
        }
    }
    else if (d[5] == 0 && d[6] == 1 && d[7] == 0)
    {
        spdlog::info("[Gazebo/OrgoDeck] alarm cleared: old_alarm={} height_m={:.5f}", alarm_, measured_m);
        alarm_ = 0;
    }
    else if ((d[5] == 0xf0 || d[5] == 0x0f) && d[6] == 0 && d[7] == 0)
    {
        const bool is_up = d[5] == 0xf0;
        const char *cmd  = is_up ? "up" : "down";
        if (const char *why = motionDropReason(/*require_origin=*/false))
        {
            spdlog::warn("[Gazebo/OrgoDeck] motion command dropped: cmd={} reason={} homed={} alarm={} phase={} height_m={:.5f}",
                         cmd, why, homed_, alarm_, phaseName(phase_), measured_m);
        }
        else
        {
            const double target       = is_up ? kTravelM : 0.0;
            const int16_t pulses      = quantizePulses(measured_m);
            const bool already_at_end = is_up ? (pulses >= kTravelPulses - kTolerancePulses)
                                              : (pulses <= kTolerancePulses);
            if (already_at_end)
            {
                spdlog::info("[Gazebo/OrgoDeck] motion command already at limit: cmd={} pulses={} height_m={:.5f}",
                             cmd, pulses, measured_m);
                halt();
            }
            else
            {
                spdlog::info("[Gazebo/OrgoDeck] motion command accepted: cmd={} target_m={:.5f} height_m={:.5f}",
                             cmd, target, measured_m);
                move(Phase::Travel, target, is_up ? 1 : -1);
            }
        }
    }
    else if (d[5] == 0 && d[6] == 2 && d[7] == 0xcc)
    {
        if (const char *why = motionDropReason(/*require_origin=*/false))
        {
            spdlog::warn("[Gazebo/OrgoDeck] motion command dropped: cmd=origin reason={} homed={} alarm={} phase={} height_m={:.5f}",
                         why, homed_, alarm_, phaseName(phase_), measured_m);
        }
        else
        {
            homed_               = false;
            const int16_t pulses = quantizePulses(measured_m);
            if (pulses >= kTravelPulses - kTolerancePulses)
            {
                spdlog::info("[Gazebo/OrgoDeck] motion command accepted: cmd=origin starting_at_top=true height_m={:.5f}",
                             measured_m);
                move(Phase::HomeDown, 0.0, -1);
            }
            else
            {
                spdlog::info("[Gazebo/OrgoDeck] motion command accepted: cmd=origin height_m={:.5f}", measured_m);
                move(Phase::HomeUp, kTravelM, 1);
            }
        }
    }
    else
    {
        spdlog::warn("[Gazebo/OrgoDeck] frame rejected: id=0x{:x} len={} index=0x{:02x}{:02x} sub=0x{:02x} bytes={:02x} {:02x} {:02x} {:02x} reason=unsupported_control",
                     request.can_id, request.can_dlc, d[2], d[1], d[3], d[4], d[5], d[6], d[7]);
        return std::nullopt;
    }
    return reply(request, true);
}

double OrgoDeckController::velocity(double measured_m, double dt_s)
{
    if (!std::isfinite(measured_m) || !std::isfinite(dt_s) || dt_s <= 0 || !direction_) return 0.0;
    if ((target_m_ - measured_m) * direction_ <= kToleranceM + kFloatBoundaryEpsM)
    {
        if (phase_ == Phase::HomeUp)
        {
            spdlog::info("[Gazebo/OrgoDeck] phase change: home_up -> home_down height_m={:.5f} target_m={:.5f}",
                         measured_m, 0.0);
            move(Phase::HomeDown, 0.0, -1);
        }
        else
        {
            const Phase finished = phase_;
            if (finished == Phase::HomeDown)
            {
                homed_ = true;
                spdlog::info("[Gazebo/OrgoDeck] phase change: home_down -> idle trigger=homing_done height_m={:.5f}",
                             measured_m);
            }
            else if (finished == Phase::Braking)
            {
                spdlog::info("[Gazebo/OrgoDeck] phase change: braking -> idle trigger=braking_done height_m={:.5f} target_m={:.5f}",
                             measured_m, target_m_);
            }
            else
            {
                spdlog::info("[Gazebo/OrgoDeck] phase change: {} -> idle trigger=arrival height_m={:.5f} target_m={:.5f}",
                             phaseName(finished), measured_m, target_m_);
            }
            halt();
            return 0.0;
        }
    }
    const double cruise_mps = direction_ > 0 ? up_speed_mps_ : down_speed_mps_;
    const double brake_mps2 = cruise_mps * cruise_mps / (2.0 * kStopDistanceM);
    const double distance_m = std::abs(target_m_ - measured_m);
    const double speed      = phase_ == Phase::Braking ? std::sqrt(2.0 * brake_mps2 * distance_m) : cruise_mps;
    return direction_ * std::min({cruise_mps, speed, distance_m / dt_s});
}

}// namespace gazebo_sim

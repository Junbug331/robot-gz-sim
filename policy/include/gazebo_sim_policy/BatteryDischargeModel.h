#pragma once

// Pure-math, ROS-free and Gazebo-free drivetrain battery discharge/voltage-sag model,
// dock standstill electrical holding-torque controller, and native wheel-drive fault parser.

#include "gazebo_sim_policy/FaultPolicy.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <sstream>
#include <string>

namespace gazebo_sim
{

// ------------------------------------------------------------------ drive fault bit contract
// Simulator diagnostic bits (bits 0..1) remain strictly separate from native drive fault codes
// (bits 2..31) so consumers can mask diagnostics without hiding real motor drive faults.
inline constexpr uint32_t kSimDiagFaultSlipBit       = 1u << 0;
inline constexpr uint32_t kSimDiagFaultEncDropoutBit = 1u << 1;
inline constexpr uint32_t kSimDiagFaultMask          = kSimDiagFaultSlipBit | kSimDiagFaultEncDropoutBit;

inline constexpr uint32_t kNativeFaultOvercurrentBit = 1u << 2;  // 0x0004
inline constexpr uint32_t kNativeFaultOvertempBit    = 1u << 3;  // 0x0008
inline constexpr uint32_t kNativeFaultUndervoltBit   = 1u << 4;  // 0x0010
inline constexpr uint32_t kNativeFaultStallBit       = 1u << 5;  // 0x0020
inline constexpr uint32_t kNativeFaultMask           = ~kSimDiagFaultMask;

// ------------------------------------------------------------------ battery discharge & sag model
struct BatteryDischargeConfig
{
    bool   enabled                  = false;  // Opt-in; false preserves exact nominal_voltage_v rail.
    double nominal_voltage_v        = 48.0;   // Full-charge open-circuit bus voltage [V].
    double min_voltage_v            = 0.0;    // Empty-pack OCV floor [V]; <= 0 derives 0.85 * nominal_voltage_v.
    double capacity_ah              = 40.0;   // Usable pack capacity [Ah].
    double initial_soc              = 1.0;    // Initial state of charge in [0, 1].
    double idle_current_a           = 1.5;    // Quiescent electronics / hotel draw [A].
    double load_current_per_rad_s   = 0.6;    // Traction draw per (|w_l| + |w_r|) [A / (rad/s)].
    double accel_current_per_rad_s2 = 0.15;   // Acceleration draw per (|dw_l/dt| + |dw_r/dt|) [A / (rad/s^2)].
    double hold_current_a           = 0.0;    // Extra standstill winding-lock current [A] while dock hold is engaged.
    double internal_resistance_ohm  = 0.035;  // Series pack + harness resistance [Ohm].
    double undervoltage_cutoff_v    = 0.0;    // Undervoltage fault threshold [V]; <= 0 disables cutoff flag.
};

struct BatteryDischargeState
{
    double soc           = 1.0;
    double ocv_v         = 48.0;
    double bus_voltage_v = 48.0;
    double current_a     = 0.0;
    double discharged_ah = 0.0;
    double discharged_wh = 0.0;
    bool   undervoltage  = false;
};

inline bool validateBatteryDischargeConfig(const BatteryDischargeConfig &cfg, std::string &why)
{
    auto finite = [](double v) { return std::isfinite(v); };
    if (!finite(cfg.nominal_voltage_v) || cfg.nominal_voltage_v <= 0.0)
    {
        why = "nominal_voltage_v must be finite and > 0";
        return false;
    }
    if (!finite(cfg.min_voltage_v) || cfg.min_voltage_v < 0.0 ||
        (cfg.min_voltage_v > 0.0 && cfg.min_voltage_v >= cfg.nominal_voltage_v))
    {
        why = "min_voltage_v must be finite, >= 0, and < nominal_voltage_v when positive";
        return false;
    }
    if (!finite(cfg.capacity_ah) || cfg.capacity_ah <= 0.0)
    {
        why = "capacity_ah must be finite and > 0";
        return false;
    }
    if (!finite(cfg.initial_soc) || cfg.initial_soc < 0.0 || cfg.initial_soc > 1.0)
    {
        why = "initial_soc must be finite and in [0, 1]";
        return false;
    }
    if (!finite(cfg.idle_current_a) || cfg.idle_current_a < 0.0)
    {
        why = "idle_current_a must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.load_current_per_rad_s) || cfg.load_current_per_rad_s < 0.0)
    {
        why = "load_current_per_rad_s must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.accel_current_per_rad_s2) || cfg.accel_current_per_rad_s2 < 0.0)
    {
        why = "accel_current_per_rad_s2 must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.hold_current_a) || cfg.hold_current_a < 0.0)
    {
        why = "hold_current_a must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.internal_resistance_ohm) || cfg.internal_resistance_ohm < 0.0)
    {
        why = "internal_resistance_ohm must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.undervoltage_cutoff_v) || cfg.undervoltage_cutoff_v < 0.0)
    {
        why = "undervoltage_cutoff_v must be finite and >= 0";
        return false;
    }
    return true;
}

class BatteryDischargeModel
{
public:
    BatteryDischargeModel() { reset(BatteryDischargeConfig{}); }
    explicit BatteryDischargeModel(const BatteryDischargeConfig &cfg) { reset(cfg); }

    void reset(const BatteryDischargeConfig &cfg)
    {
        cfg_                 = cfg;
        state_               = BatteryDischargeState{};
        state_.soc           = std::clamp(std::isfinite(cfg_.initial_soc) ? cfg_.initial_soc : 1.0, 0.0, 1.0);
        state_.ocv_v         = cfg_.enabled ? openCircuitVoltageV(state_.soc) : cfg_.nominal_voltage_v;
        state_.bus_voltage_v = state_.ocv_v;
        state_.current_a     = 0.0;
        state_.discharged_ah = 0.0;
        state_.discharged_wh = 0.0;
        state_.undervoltage  = cfg_.enabled && cfg_.undervoltage_cutoff_v > 0.0 &&
                               state_.bus_voltage_v < cfg_.undervoltage_cutoff_v;
    }

    // Smooth monotonic OCV curve over SoC in [0, 1]:
    //   V_oc(s) = V_empty + (V_full - V_empty) * (0.75 * s + 0.25 * sqrt(s))
    // Matches exact endpoints V_oc(1) = V_full, V_oc(0) = V_empty with a realistic low-SoC knee.
    double openCircuitVoltageV(double soc) const
    {
        const double s      = std::clamp(soc, 0.0, 1.0);
        const double v_full = cfg_.nominal_voltage_v;
        const double v_empty =
            (cfg_.min_voltage_v > 0.0 && cfg_.min_voltage_v < v_full) ? cfg_.min_voltage_v : (0.85 * v_full);
        const double frac = 0.75 * s + 0.25 * std::sqrt(s);
        return v_empty + (v_full - v_empty) * frac;
    }

    const BatteryDischargeState &step(double dt_s, double left_vel_rad_s, double right_vel_rad_s,
                                      double left_accel_rad_s2, double right_accel_rad_s2,
                                      bool hold_active = false)
    {
        if (!cfg_.enabled)
        {
            state_.ocv_v         = cfg_.nominal_voltage_v;
            state_.bus_voltage_v = cfg_.nominal_voltage_v;
            state_.current_a     = 0.0;
            state_.undervoltage  = false;
            return state_;
        }
        if (!std::isfinite(dt_s) || dt_s <= 0.0) return state_;

        const double wl = std::isfinite(left_vel_rad_s) ? std::abs(left_vel_rad_s) : 0.0;
        const double wr = std::isfinite(right_vel_rad_s) ? std::abs(right_vel_rad_s) : 0.0;
        const double al = std::isfinite(left_accel_rad_s2) ? std::abs(left_accel_rad_s2) : 0.0;
        const double ar = std::isfinite(right_accel_rad_s2) ? std::abs(right_accel_rad_s2) : 0.0;

        const double i_base     = cfg_.idle_current_a + (hold_active ? cfg_.hold_current_a : 0.0);
        const double i_traction = cfg_.load_current_per_rad_s * (wl + wr) + cfg_.accel_current_per_rad_s2 * (al + ar);
        const double current_a  = std::max(0.0, i_base + i_traction);

        const double d_ah = current_a * (dt_s / 3600.0);
        const double cap  = std::max(1e-6, cfg_.capacity_ah);
        state_.discharged_ah += d_ah;
        state_.soc = std::clamp(state_.soc - (d_ah / cap), 0.0, 1.0);

        const double ocv_v         = openCircuitVoltageV(state_.soc);
        const double bus_voltage_v = std::max(0.0, ocv_v - current_a * cfg_.internal_resistance_ohm);

        state_.current_a     = current_a;
        state_.ocv_v         = ocv_v;
        state_.bus_voltage_v = bus_voltage_v;
        state_.discharged_wh += bus_voltage_v * d_ah;
        state_.undervoltage =
            (cfg_.undervoltage_cutoff_v > 0.0) && (bus_voltage_v < cfg_.undervoltage_cutoff_v);
        return state_;
    }

    const BatteryDischargeConfig &config() const { return cfg_; }
    const BatteryDischargeState  &state() const { return state_; }

private:
    BatteryDischargeConfig cfg_{};
    BatteryDischargeState  state_{};
};

// ------------------------------------------------------------------ dock standstill hold controller
struct StandstillHoldConfig
{
    double hold_torque_nm         = 0.0;   // Max electrical holding torque per wheel [N*m]; <= 0 disables hold mode.
    double engage_max_speed_rad_s = 0.45;  // Wheel speed ceiling [rad/s] to lock rotor (cf. VESC 600 ERPM ~= 0.43 rad/s).
    double hold_kp_nm_per_rad     = 80.0;  // Rotor angle stiffness [N*m / rad].
    double hold_kd_nm_s_per_rad   = 8.0;   // Rotor damping [N*m*s / rad].
    double hold_current_a         = 5.0;   // Electrical holding current [A] while locked (cf. VESC hold_current_a=5.0 A).
};

struct StandstillHoldOutput
{
    bool   engaged         = false;
    double left_torque_nm  = 0.0;
    double right_torque_nm = 0.0;
    double hold_current_a  = 0.0;
};

inline bool validateStandstillHoldConfig(const StandstillHoldConfig &cfg, std::string &why)
{
    auto finite = [](double v) { return std::isfinite(v); };
    if (!finite(cfg.hold_torque_nm) || cfg.hold_torque_nm < 0.0)
    {
        why = "hold_torque_nm must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.engage_max_speed_rad_s) || cfg.engage_max_speed_rad_s < 0.0)
    {
        why = "engage_max_speed_rad_s must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.hold_kp_nm_per_rad) || cfg.hold_kp_nm_per_rad < 0.0)
    {
        why = "hold_kp_nm_per_rad must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.hold_kd_nm_s_per_rad) || cfg.hold_kd_nm_s_per_rad < 0.0)
    {
        why = "hold_kd_nm_s_per_rad must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.hold_current_a) || cfg.hold_current_a < 0.0)
    {
        why = "hold_current_a must be finite and >= 0";
        return false;
    }
    return true;
}

class StandstillHoldController
{
public:
    StandstillHoldController() = default;
    explicit StandstillHoldController(const StandstillHoldConfig &cfg) : cfg_(cfg) {}

    void reset(const StandstillHoldConfig &cfg)
    {
        cfg_ = cfg;
        disengage();
    }

    void disengage()
    {
        engaged_            = false;
        lock_pos_left_rad_  = 0.0;
        lock_pos_right_rad_ = 0.0;
    }

    // Evaluate one physics tick. Engages electrical rotor lock when hold_torque_nm > 0, the drive is
    // enabled, commanded wheel speeds are inside deadband, and measured wheel speeds have settled
    // below engage_max_speed_rad_s (or explicit_hold_override is active).
    StandstillHoldOutput step(bool enabled, double cmd_left_rad_s, double cmd_right_rad_s, double deadband_rad_s,
                              double pos_left_rad, double pos_right_rad, double vel_left_rad_s, double vel_right_rad_s,
                              bool explicit_hold_override = false)
    {
        StandstillHoldOutput out;
        if (cfg_.hold_torque_nm <= 0.0 || !enabled)
        {
            disengage();
            return out;
        }

        const double db = std::max(0.0, deadband_rad_s);
        const bool zero_cmd =
            std::isfinite(cmd_left_rad_s) && std::isfinite(cmd_right_rad_s) &&
            std::abs(cmd_left_rad_s) <= db && std::abs(cmd_right_rad_s) <= db;
        if (!zero_cmd && !explicit_hold_override)
        {
            disengage();
            return out;
        }

        if (!std::isfinite(pos_left_rad) || !std::isfinite(pos_right_rad) ||
            !std::isfinite(vel_left_rad_s) || !std::isfinite(vel_right_rad_s))
        {
            disengage();
            return out;
        }

        if (!engaged_)
        {
            const bool slow_enough = std::abs(vel_left_rad_s) <= cfg_.engage_max_speed_rad_s &&
                                     std::abs(vel_right_rad_s) <= cfg_.engage_max_speed_rad_s;
            if (!slow_enough) return out;
            engaged_            = true;
            lock_pos_left_rad_  = pos_left_rad;
            lock_pos_right_rad_ = pos_right_rad;
        }

        const double err_l = lock_pos_left_rad_ - pos_left_rad;
        const double err_r = lock_pos_right_rad_ - pos_right_rad;
        const double raw_l = cfg_.hold_kp_nm_per_rad * err_l - cfg_.hold_kd_nm_s_per_rad * vel_left_rad_s;
        const double raw_r = cfg_.hold_kp_nm_per_rad * err_r - cfg_.hold_kd_nm_s_per_rad * vel_right_rad_s;

        out.engaged         = true;
        out.left_torque_nm  = std::clamp(raw_l, -cfg_.hold_torque_nm, cfg_.hold_torque_nm);
        out.right_torque_nm = std::clamp(raw_r, -cfg_.hold_torque_nm, cfg_.hold_torque_nm);
        out.hold_current_a  = cfg_.hold_current_a;
        return out;
    }

    bool   engaged() const { return engaged_; }
    double lockPosLeftRad() const { return lock_pos_left_rad_; }
    double lockPosRightRad() const { return lock_pos_right_rad_; }
    const StandstillHoldConfig &config() const { return cfg_; }

private:
    StandstillHoldConfig cfg_{};
    bool                 engaged_            = false;
    double               lock_pos_left_rad_  = 0.0;
    double               lock_pos_right_rad_ = 0.0;
};

// ------------------------------------------------------------------ wheel fault topic parser
struct WheelFaultCommand
{
    bool     native_only       = false;  // True for "native <spec> <duration_s>" form.
    double   slip_multiplier   = 1.0;
    bool     encoder_dropout   = false;
    bool     stream_silence    = false;
    double   duration_s        = 0.0;
    uint32_t native_fault_mask = 0u;     // Guaranteed (native_fault_mask & kSimDiagFaultMask) == 0.
};

inline bool parseNativeFaultToken(const std::string &raw_token, uint32_t &out_bits, std::string &why)
{
    std::string tok;
    tok.reserve(raw_token.size());
    for (unsigned char c : raw_token)
    {
        if (!std::isspace(c)) tok.push_back(static_cast<char>(std::tolower(c)));
    }
    if (tok.empty())
    {
        why = "empty native fault token";
        return false;
    }
    if (tok == "none" || tok == "clear" || tok == "0" || tok == "0x0")
    {
        out_bits = 0u;
        return true;
    }
    if (tok == "overcurrent")
    {
        out_bits = kNativeFaultOvercurrentBit;
        return true;
    }
    if (tok == "overtemp" || tok == "overtemperature")
    {
        out_bits = kNativeFaultOvertempBit;
        return true;
    }
    if (tok == "undervoltage" || tok == "undervolt")
    {
        out_bits = kNativeFaultUndervoltBit;
        return true;
    }
    if (tok == "stall")
    {
        out_bits = kNativeFaultStallBit;
        return true;
    }

    // Numeric decimal or 0x... hex mask; refuse any bit overlapping kSimDiagFaultMask (0x3).
    try
    {
        size_t              pos = 0u;
        const unsigned long val = std::stoul(tok, &pos, 0);
        if (pos != tok.size() || val > std::numeric_limits<uint32_t>::max())
        {
            why = "unrecognized native fault token '" + raw_token + "'";
            return false;
        }
        const uint32_t mask = static_cast<uint32_t>(val);
        if ((mask & kSimDiagFaultMask) != 0u)
        {
            why = "native fault mask '" + raw_token +
                  "' overlaps reserved simulator diagnostic bits 0x3 (use bits >= 2)";
            return false;
        }
        out_bits = mask;
        return true;
    }
    catch (...)
    {
        why = "unrecognized native fault token '" + raw_token + "'";
        return false;
    }
}

inline bool parseNativeFaultSpec(const std::string &spec, uint32_t &out_mask, std::string &why)
{
    if (spec.empty())
    {
        why = "empty native fault spec";
        return false;
    }
    uint32_t    combined = 0u;
    std::size_t start    = 0u;
    while (start <= spec.size())
    {
        std::size_t sep = spec.find_first_of("|+,", start);
        if (sep == std::string::npos) sep = spec.size();
        const std::string part = spec.substr(start, sep - start);
        uint32_t          bits = 0u;
        if (!parseNativeFaultToken(part, bits, why)) return false;
        combined |= bits;
        if (sep == spec.size()) break;
        start = sep + 1u;
    }
    out_mask = combined;
    return true;
}

inline bool parseWheelFaultCommand(const std::string &payload, WheelFaultCommand &out, std::string &why)
{
    out = WheelFaultCommand{};
    std::istringstream iss(payload);
    std::string        first;
    if (!(iss >> first))
    {
        why = "empty wheel fault payload";
        return false;
    }

    std::string first_lc = first;
    for (char &c : first_lc) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));

    if (first_lc == "native")
    {
        std::string spec;
        double      duration_s = 0.0;
        if (!(iss >> spec >> duration_s))
        {
            why = "expected 'native <fault_spec> <duration_s>'";
            return false;
        }
        if (!validateFaultDurationS(duration_s, why)) return false;
        uint32_t native_mask = 0u;
        if (!parseNativeFaultSpec(spec, native_mask, why)) return false;
        out.native_only       = true;
        out.duration_s        = duration_s;
        out.native_fault_mask = native_mask;
        return true;
    }

    // Legacy 4-token or extended 5-token format:
    //   "<slip_mult> <enc_drop_0_1> <silence_0_1> <duration_s> [native_fault_spec]"
    std::istringstream full(payload);
    double             slip_mult  = 1.0;
    int                enc_drop   = 0;
    int                silence    = 0;
    double             duration_s = 0.0;
    if (!(full >> slip_mult >> enc_drop >> silence >> duration_s))
    {
        why = "expected '<slip_mult> <enc_drop> <silence> <duration_s> [native_fault]'";
        return false;
    }
    if (!std::isfinite(slip_mult) || slip_mult <= 0.0)
    {
        why = "slip_mult must be finite and > 0";
        return false;
    }
    if (!validateFaultDurationS(duration_s, why)) return false;

    uint32_t    native_mask = 0u;
    std::string extra_spec;
    if (full >> extra_spec)
    {
        if (!parseNativeFaultSpec(extra_spec, native_mask, why)) return false;
    }

    out.native_only       = false;
    out.slip_multiplier   = std::max(0.1, slip_mult);
    out.encoder_dropout   = enc_drop != 0;
    out.stream_silence    = silence != 0;
    out.duration_s        = duration_s;
    out.native_fault_mask = native_mask;
    return true;
}

}  // namespace gazebo_sim

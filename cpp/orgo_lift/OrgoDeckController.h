#pragma once

#include <linux/can.h>
#include <cstdint>
#include <optional>

namespace gazebo_sim
{

class OrgoDeckController
{
public:
    static constexpr double  kTravelM             = 0.100;
    static constexpr double  kPulsesPerM          = 120000.0;
    static constexpr int     kTravelPulses        = 12000;
    static constexpr int     kTolerancePulses     = 4;
    // Measured loaded stroke times on rig .93: ~9.3 s UP, ~8.9 s DOWN across 100 mm travel.
    static constexpr double  kDefaultUpSpeedMps   = kTravelM / 9.3;
    static constexpr double  kDefaultDownSpeedMps = kTravelM / 8.9;
    static constexpr uint8_t kAlarmOverCurrent    = 0x01;
    static constexpr uint8_t kAlarmDiffError      = 0x10;

    struct Config
    {
        uint8_t alarm                     = 0;
        double  up_speed_mps              = kDefaultUpSpeedMps;
        double  down_speed_mps            = kDefaultDownSpeedMps;
        double  load_speed_drop_per_100kg = 0.0;  // Fractional UP speed drop per 100 kg payload [0..0.8]; 0 disables.
        double  payload_mass_kg           = 0.0;  // Deck payload mass [kg] (>= 0).
        double  overload_mass_kg          = 0.0;  // Optional UP overload alarm threshold [kg]; 0 disables.
        double  channel2_skew_mm          = 0.0;  // Opt-in static channel-2 position offset [mm].
        double  channel2_speed_scale      = 1.0;  // Opt-in channel-2 travel rate relative to channel 1 (1.0 = synced).
        double  diff_alarm_threshold_mm   = 0.0;  // Optional |ch1 - ch2| threshold [mm] to latch alarm 0x10; 0 disables.
        double  post_lower_settle_s       = 0.0;  // Post-lowering settle window [s] before motion_ready; 0 disables.
    };

    explicit OrgoDeckController(uint8_t alarm = 0);
    explicit OrgoDeckController(const Config &config);

    static int16_t quantizePulses(double measured_m);
    // Joint positions are metres above the bottom stop.
    std::optional<can_frame> handle(const can_frame &request, double measured_m);
    double velocity(double measured_m, double dt_s);
    void halt();

    void setPayloadMassKg(double mass_kg);
    void setLoadForceN(double force_n);

    double  upSpeedMps() const { return up_speed_mps_; }
    double  downSpeedMps() const { return down_speed_mps_; }
    double  effectiveUpSpeedMps() const;
    double  payloadMassKg() const { return payload_mass_kg_; }
    double  channel2HeightM(double measured_m) const;
    int16_t channel2Pulses(double measured_m) const;
    bool    homed() const { return homed_; }
    bool    settling() const { return phase_ == Phase::Settling; }
    double  settleRemainingS() const { return settle_remaining_s_; }
    bool    motionReady() const { return alarm_ == 0 && phase_ == Phase::Idle; }
    uint8_t alarmCode() const { return alarm_; }

private:
    enum class Phase
    {
        Idle,
        Travel,
        HomeUp,
        HomeDown,
        Braking,
        Settling,
        Emergency
    };
    Phase   phase_                     = Phase::Idle;
    bool    homed_                     = false;
    uint8_t alarm_                     = 0;
    double  up_speed_mps_              = kDefaultUpSpeedMps;
    double  down_speed_mps_            = kDefaultDownSpeedMps;
    double  load_speed_drop_per_100kg_ = 0.0;
    double  payload_mass_kg_           = 0.0;
    double  overload_mass_kg_          = 0.0;
    double  channel2_skew_mm_          = 0.0;
    double  channel2_speed_scale_      = 1.0;
    double  diff_alarm_threshold_mm_   = 0.0;
    double  post_lower_settle_s_       = 0.0;
    double  settle_remaining_s_        = 0.0;
    bool    have_prev_measured_        = false;
    double  prev_measured_m_           = 0.0;
    double  ch2_drift_m_               = 0.0;
    double  target_m_                  = 0.0;
    int     direction_                 = 0;

    void move(Phase phase, double target_m, int direction);
    void updateChannel2Tracking(double measured_m);
    const char *motionDropReason(bool require_origin) const;
    static const char *phaseName(Phase phase);
};

}// namespace gazebo_sim

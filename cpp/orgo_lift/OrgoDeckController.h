#pragma once

#include <linux/can.h>
#include <cstdint>
#include <optional>

namespace gazebo_sim
{

class OrgoDeckController
{
public:
    static constexpr double kTravelM             = 0.100;
    static constexpr double kPulsesPerM          = 120000.0;
    static constexpr int    kTravelPulses        = 12000;
    static constexpr int    kTolerancePulses     = 4;
    // Measured loaded stroke times on rig .93: ~9.3 s UP, ~8.9 s DOWN across 100 mm travel.
    static constexpr double kDefaultUpSpeedMps   = kTravelM / 9.3;
    static constexpr double kDefaultDownSpeedMps = kTravelM / 8.9;

    struct Config
    {
        uint8_t alarm          = 0;
        double  up_speed_mps   = kDefaultUpSpeedMps;
        double  down_speed_mps = kDefaultDownSpeedMps;
    };

    explicit OrgoDeckController(uint8_t alarm = 0);
    explicit OrgoDeckController(const Config &config);

    static int16_t quantizePulses(double measured_m);
    // Joint positions are metres above the bottom stop.
    std::optional<can_frame> handle(const can_frame &request, double measured_m);
    double velocity(double measured_m, double dt_s);
    void halt();

    double upSpeedMps() const { return up_speed_mps_; }
    double downSpeedMps() const { return down_speed_mps_; }
    bool homed() const { return homed_; }

private:
    enum class Phase
    {
        Idle,
        Travel,
        HomeUp,
        HomeDown,
        Braking,
        Emergency
    };
    Phase phase_           = Phase::Idle;
    bool homed_            = false;
    uint8_t alarm_         = 0;
    double up_speed_mps_   = kDefaultUpSpeedMps;
    double down_speed_mps_ = kDefaultDownSpeedMps;
    double target_m_       = 0;
    int direction_         = 0;
    void move(Phase phase, double target_m, int direction);
    const char *motionDropReason(bool require_origin) const;
    static const char *phaseName(Phase phase);
};

}// namespace gazebo_sim

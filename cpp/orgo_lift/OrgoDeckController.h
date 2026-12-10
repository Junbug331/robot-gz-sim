#pragma once

#include <linux/can.h>
#include <cstdint>
#include <optional>

namespace gazebo_sim
{

class OrgoDeckController
{
public:
    explicit OrgoDeckController(uint8_t alarm = 0) : alarm_(alarm) {}
    // Joint positions are metres above the bottom stop.
    std::optional<can_frame> handle(const can_frame &request, double measured_m);
    double velocity(double measured_m, double dt_s);
    void halt();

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
    Phase phase_ = Phase::Idle;
    bool homed_  = false;
    uint8_t alarm_;
    double target_m_ = 0;
    int direction_   = 0;
    void move(Phase phase, double target_m, int direction);
    const char *motionDropReason(bool require_origin) const;
    static const char *phaseName(Phase phase);
};

}// namespace gazebo_sim

#include "gazebo_sim_policy/CasterCantTorque.h"

#include <cmath>
#include <gtest/gtest.h>

namespace
{

TEST(CasterCantTorqueTest, ZeroTiltProducesZeroTorque)
{
    gazebo_sim::policy::CasterCantSpec s{};
    s.tilt_rad = 0.0;
    EXPECT_DOUBLE_EQ(gazebo_sim::policy::computeCasterCantTorqueNm(s, 0.5), 0.0);
}

TEST(CasterCantTorqueTest, StableEquilibriumAtDownhillDirection)
{
    gazebo_sim::policy::CasterCantSpec s{};
    s.ml_kgm            = 0.03375;
    s.tilt_rad          = 0.80 * M_PI / 180.0;
    s.dir_rad           = 145.1 * M_PI / 180.0;
    s.initial_trail_rad = M_PI;

    const double q_eq = s.dir_rad - s.initial_trail_rad;
    EXPECT_NEAR(gazebo_sim::policy::computeCasterCantTorqueNm(s, q_eq), 0.0, 1e-12);
    // Displaced below equilibrium -> positive restoring torque toward q_eq
    EXPECT_GT(gazebo_sim::policy::computeCasterCantTorqueNm(s, q_eq - 0.3), 0.0);
    // Displaced above equilibrium -> negative restoring torque toward q_eq
    EXPECT_LT(gazebo_sim::policy::computeCasterCantTorqueNm(s, q_eq + 0.3), 0.0);
    // Peak magnitude at 90 deg from equilibrium: mL * g * sin(0.80 deg) ~= 0.004622 Nm
    EXPECT_NEAR(gazebo_sim::policy::computeCasterCantTorqueNm(s, q_eq - M_PI / 2.0),
                0.03375 * 9.81 * std::sin(0.80 * M_PI / 180.0),
                1e-9);
}

}  // namespace

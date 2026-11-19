#include <gtest/gtest.h>
#include <limits>
#include "goal_stop_acceleration.h"

TEST(GoalStopAcceleration, DecelerationIsBoundedAndRamped) {
    GoalStopAcceleration controller;
    EXPECT_DOUBLE_EQ(controller.update(0.0, 2.0, 0.0), 0.0);
    double previous = 0.0;
    for (int step = 1; step <= 30; ++step) {
        const double command = controller.update(0.0, 2.0, step * 0.1);
        EXPECT_LE(command, 0.0); EXPECT_GE(command, -0.5);
        EXPECT_LE(std::abs(command - previous), 0.050001);
        previous = command;
    }
    EXPECT_DOUBLE_EQ(previous, -0.5);
}

TEST(GoalStopAcceleration, NoPropulsionAndNoBrakeHold) {
    GoalStopAcceleration controller;
    controller.update(0.0, 1.0, 0.0);
    EXPECT_LT(controller.update(0.0, 1.0, 0.1), 0.0);
    EXPECT_DOUBLE_EQ(controller.update(0.0, 0.0, 0.2), 0.0);
    EXPECT_DOUBLE_EQ(controller.update(0.0, 0.05, 0.3), 0.0);
    controller.reset();
    EXPECT_DOUBLE_EQ(controller.update(3.0, 1.0, 0.4), 0.0);
}

TEST(GoalStopAcceleration, IdealForwardVehicleStopsWithoutReversing) {
    GoalStopAcceleration controller;
    double speed = 2.0;
    for (int step = 0; step < 300; ++step) {
        const double command = controller.update(0.0, speed, step * 0.1);
        EXPECT_LE(command, 0.0);
        speed += command * 0.1;
        EXPECT_GE(speed, 0.0);
    }
    EXPECT_LE(speed, 0.1);
}

TEST(GoalStopAcceleration, ReverseMotionIsOpposedAndResetClearsOldOutput) {
    GoalStopAcceleration controller;
    controller.update(0.0, -2.0, 0.0);
    EXPECT_GT(controller.update(0.0, -2.0, 0.1), 0.0);
    controller.reset();
    EXPECT_DOUBLE_EQ(controller.update(0.0, 2.0, 10.0), 0.0);
}

TEST(GoalStopAcceleration, InvalidNumbersCannotBecomeCommands) {
    GoalStopAcceleration controller;
    EXPECT_THROW(controller.update(0.0, std::numeric_limits<double>::quiet_NaN(), 0.0), std::invalid_argument);
    EXPECT_THROW(controller.update(-1.0, 2.0, 0.0), std::invalid_argument);
    EXPECT_THROW(GoalStopAcceleration(-1.0), std::invalid_argument);
}

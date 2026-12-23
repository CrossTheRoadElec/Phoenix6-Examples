#pragma once

#include "RobotContainer.hpp"

#include "ctre/phoenix6/HootAutoReplay.hpp"
#include "wpi/commands2/CommandPtr.hpp"
#include "wpi/framework/TimedRobot.hpp"

class Robot : public wpi::TimedRobot {
public:
    Robot();
    void RobotPeriodic() override;
    void DisabledStart() override;
    void DisabledPeriodic() override;
    void DisabledEnd() override;
    void AutonomousStart() override;
    void AutonomousPeriodic() override;
    void AutonomousEnd() override;
    void TeleopStart() override;
    void TeleopPeriodic() override;
    void TeleopEnd() override;
    void UtilityStart() override;
    void UtilityPeriodic() override;
    void UtilityEnd() override;
    void SimulationStart() override;
    void SimulationPeriodic() override;

private:
    ctre::phoenix6::HootReplay replay{"./logs/example.hoot"};

    wpi::cmd::Command *autonomousCommand;
    RobotContainer container;

    /* log and replay timestamp and Driver Station data */
    ctre::phoenix6::HootAutoReplay timeAndDSReplay = ctre::phoenix6::HootAutoReplay{}
        .WithTimestampReplay()
        .WithDriverStationReplay()
        .WithJoystickReplay();
};

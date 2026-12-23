#include "Robot.hpp"

#include "wpi/commands2/CommandScheduler.hpp"

Robot::Robot() {
    AddPeriodic([this] { timeAndDSReplay.Update(); }, DEFAULT_PERIOD, -1_ms);
}

void Robot::RobotPeriodic() {
    wpi::cmd::CommandScheduler::GetInstance().Run();
}

void Robot::DisabledStart() {}

void Robot::DisabledPeriodic() {}

void Robot::DisabledEnd() {}

void Robot::AutonomousStart() {
    autonomousCommand = container.GetAutonomousCommand();

    if (autonomousCommand) {
        wpi::cmd::CommandScheduler::GetInstance().Schedule(autonomousCommand);
    }
}

void Robot::AutonomousPeriodic() {}

void Robot::AutonomousEnd() {}

void Robot::TeleopStart() {
    if (autonomousCommand) {
        wpi::cmd::CommandScheduler::GetInstance().Cancel(autonomousCommand);
    }
}

void Robot::TeleopPeriodic() {}

void Robot::TeleopEnd() {}

void Robot::UtilityStart() {
    wpi::cmd::CommandScheduler::GetInstance().CancelAll();
}

void Robot::UtilityPeriodic() {}

void Robot::UtilityEnd() {}

void Robot::SimulationStart() {}

void Robot::SimulationPeriodic() {}

#ifndef RUNNING_WPILIB_TESTS
int main() {
    return wpi::StartRobot<Robot>();
}
#endif

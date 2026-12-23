// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "Robot.hpp"

#include "wpi/commands2/CommandScheduler.hpp"

Robot::Robot() {}

void Robot::RobotPeriodic() {
  wpi::cmd::CommandScheduler::GetInstance().Run();
}

void Robot::DisabledStart() {}

void Robot::DisabledPeriodic() {}

void Robot::DisabledEnd() {}

void Robot::AutonomousStart() {
  m_autonomousCommand = m_container.GetAutonomousCommand();

  if (m_autonomousCommand) {
    wpi::cmd::CommandScheduler::GetInstance().Schedule(m_autonomousCommand.value());
  }
}

void Robot::AutonomousPeriodic() {}

void Robot::AutonomousEnd() {}

void Robot::TeleopStart() {
  if (m_autonomousCommand) {
    wpi::cmd::CommandScheduler::GetInstance().Cancel(m_autonomousCommand.value());
  }
}

void Robot::TeleopPeriodic() {}

void Robot::TeleopEnd() {}

void Robot::UtilityStart() {
  wpi::cmd::CommandScheduler::GetInstance().CancelAll();
}

void Robot::UtilityPeriodic() {}

void Robot::UtilityEnd() {}

#ifndef RUNNING_WPILIB_TESTS
int main() {
  return wpi::StartRobot<Robot>();
}
#endif

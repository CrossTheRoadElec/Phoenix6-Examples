// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include "wpi/commands2/Command.hpp"
#include "wpi/framework/TimedRobot.hpp"

#include "RobotContainer.hpp"

class Robot : public wpi::TimedRobot {
 public:
  Robot();
  void RobotPeriodic() override;
  void DisabledStart() override;
  void DisabledPeriodic() override;
  void AutonomousStart() override;
  void AutonomousPeriodic() override;
  void TeleopStart() override;
  void TeleopPeriodic() override;
  void UtilityStart() override;
  void UtilityPeriodic() override;
  void SimulationStart() override;
  void SimulationPeriodic() override;

 private:
  // Have it null by default so that if testing teleop it
  // doesn't have undefined behavior and potentially crash.
  std::optional<wpi::cmd::CommandPtr> m_autonomousCommand;

  RobotContainer m_container;
};

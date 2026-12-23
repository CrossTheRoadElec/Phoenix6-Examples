// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include "ctre/phoenix6/CANcoder.hpp"
#include "ctre/phoenix6/TalonFX.hpp"
#include "wpi/driverstation/XboxController.hpp"
#include "wpi/framework/TimedRobot.hpp"

class Robot : public wpi::TimedRobot {
public:
  Robot();
  void RobotPeriodic() override;

  void AutonomousStart() override;
  void AutonomousPeriodic() override;

  void TeleopStart() override;
  void TeleopPeriodic() override;

  void DisabledStart() override;
  void DisabledPeriodic() override;

  void UtilityStart() override;
  void UtilityPeriodic() override;

  void SimulationStart() override;
  void SimulationPeriodic() override;

private:
  ctre::phoenix6::hardware::TalonFX m_fx{0, ctre::phoenix6::CANBus{"*"}};
  ctre::phoenix6::hardware::CANcoder m_cc{1, ctre::phoenix6::CANBus{"*"}};
  ctre::phoenix6::controls::DutyCycleOut m_out{0};

  wpi::XboxController m_joystick{0};
};

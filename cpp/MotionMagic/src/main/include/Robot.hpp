// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include "ctre/phoenix6/TalonFX.hpp"
#include "wpi/driverstation/XboxController.hpp"
#include "wpi/framework/TimedRobot.hpp"

class Robot : public wpi::TimedRobot {
  ctre::phoenix6::hardware::TalonFX m_motor{1, ctre::phoenix6::CANBus{"canivore"}};
  ctre::phoenix6::controls::MotionMagicVoltage m_mmReq{0_tr};
  wpi::XboxController m_joystick{0};
  int m_printCount = 0;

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
};

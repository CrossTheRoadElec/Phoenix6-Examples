// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include "ctre/phoenix6/CANdle.hpp"
#include "wpi/framework/TimedRobot.hpp"
#include "wpi/tunables/Selectable.hpp"

class Robot : public wpi::TimedRobot {
private:
    using RGBWColor = ctre::phoenix6::signals::RGBWColor;

    /* color can be constructed from RGBW, a WPILib Color/Color8Bit, HSV, or hex */
    static constexpr RGBWColor GREEN{0, 217, 0, 0};
    static constexpr RGBWColor WHITE = RGBWColor{wpi::util::Color::WHITE} * 0.5; /* half brightness */
    static constexpr RGBWColor VIOLET = RGBWColor::FromHSV(270_deg, 0.9, 0.8);
    static constexpr RGBWColor RED = RGBWColor::FromHex("#D9000000").value();

    /*
     * Start and end index for LED animations.
     * 0-7 are onboard, 8-399 are an external strip.
     * CANdle supports 8 animation slots (0-7).
     */
    static constexpr int kSlot0StartIdx = 8;
    static constexpr int kSlot0EndIdx = 37;

    static constexpr int kSlot1StartIdx = 38;
    static constexpr int kSlot1EndIdx = 67;

    ctre::phoenix6::hardware::CANdle m_candle{1, wpi::CANPort::CAN_S2};

    enum class AnimationType {
        None,
        ColorFlow,
        Fire,
        Larson,
        Rainbow,
        RgbFade,
        SingleFade,
        Strobe,
        Twinkle,
        TwinkleOff,
    };

    AnimationType m_anim0State{AnimationType::None};
    AnimationType m_anim1State{AnimationType::None};

    wpi::tunables::Selectable<AnimationType> m_anim0Chooser;
    wpi::tunables::Selectable<AnimationType> m_anim1Chooser;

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

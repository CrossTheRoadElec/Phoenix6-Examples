#!/usr/bin/env python3

from typing import override

import commands2
from phoenix6 import HootAutoReplay, HootReplay

from robotcontainer import RobotContainer


class MyRobot(commands2.TimedCommandRobot):
    """
    Command v2 robots are encouraged to inherit from TimedCommandRobot, which
    has an implementation of robot_periodic which runs the scheduler for you
    """

    def __init__(self) -> None:
        """
        This function is run when the robot is first started up and should be used for any
        initialization code.
        """
        super().__init__()

        self._replay = HootReplay("./logs/example.hoot")

        self._autonomous_command: commands2.Command | None = None
        # Instantiate our RobotContainer.  This will perform all our button bindings, and put our
        # autonomous chooser on the dashboard.
        self._container = RobotContainer()

        # log and replay timestamp and Driver Station data
        self._time_and_ds_replay = (
            HootAutoReplay()
            .with_timestamp_replay()
            .with_driver_station_replay()
            .with_joystick_replay()
        )
        self.add_periodic(
            self._time_and_ds_replay.update, self.DEFAULT_PERIOD / 1000, -0.001
        )

    @override
    def robot_periodic(self) -> None:
        pass

    @override
    def disabled_start(self) -> None:
        pass

    @override
    def disabled_periodic(self) -> None:
        pass

    @override
    def disabled_end(self) -> None:
        pass

    @override
    def autonomous_start(self) -> None:
        # This autonomous runs the autonomous command selected by your RobotContainer class.
        self._autonomous_command = self._container.get_autonomous_command()

        if self._autonomous_command:
            commands2.CommandScheduler.get_instance().schedule(self._autonomous_command)

    @override
    def autonomous_periodic(self) -> None:
        pass

    @override
    def autonomous_end(self) -> None:
        pass

    @override
    def teleop_start(self) -> None:
        # This makes sure that the autonomous stops running when
        # teleop starts running. If you want the autonomous to
        # continue until interrupted by another command, remove
        # this line or comment it out.
        if self._autonomous_command:
            commands2.CommandScheduler.get_instance().cancel(self._autonomous_command)

    @override
    def teleop_periodic(self) -> None:
        pass

    @override
    def teleop_end(self) -> None:
        pass

    @override
    def utility_start(self) -> None:
        # Cancels all running commands at the start of test mode
        commands2.CommandScheduler.get_instance().cancel_all()

    @override
    def utility_periodic(self) -> None:
        pass

    @override
    def utility_end(self) -> None:
        pass

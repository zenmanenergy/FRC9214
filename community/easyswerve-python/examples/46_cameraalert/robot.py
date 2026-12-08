#!/usr/bin/env python3
"""
EXAMPLE: Warn the driver when a camera drops out

Watch each camera's connection. If one that was working stops sending pictures,
the controller rumbles for a second and the console says which camera and how
many times it has happened. When it comes back the console says so too. In a
match you would not see the console, but you would feel the rumble.

Setup first: VISION_ENABLED = True in robot_settings.py, remove the # before
photonlibpy in pyproject.toml, run py -m robotpy sync, then deploy. The camera
names in robot_settings.py (CAMERAS) must match PhotonVision's exactly.

To use this example: copy this file over robot.py in the project folder
(the file next to robot_settings.py), then deploy: py -m robotpy deploy

The comments on the right explain each line. Python ignores everything
after a # sign, so they don't change what the code does.
"""

import commands2                                                     # command-based robot library
import wpilib                                                        # WPILib: the library all FRC robots use
from commands2.button import CommandXboxController                   # an Xbox controller with buttons
from wpilib.interfaces import GenericHID                             # for the rumble types

import robot_settings                                                # load robot_settings.py (your robot's settings)
from easyswerve import Drivetrain                                    # the swerve drivetrain (4 modules)

RUMBLE_S = 1.0                                                       # how long to rumble after a drop (seconds)


class MyRobot(commands2.TimedCommandRobot):                          # our robot: runs 50 times a second
    def robotInit(self) -> None:                                     # runs ONCE, when the robot code starts
        self.drivetrain = Drivetrain()                               # make the drivetrain (uses robot_settings.py)
        port = robot_settings.CONTROLLER_PORT                        # Driver Station USB slot (usually 0)
        self.controller = CommandXboxController(port)                # the driver's Xbox controller
        self.drivetrain.driveWithController(self.controller)         # left stick drives, right stick turns
        self.vision = self.drivetrain.vision                         # the cameras (set up from robot_settings.py)
        self.wasUp = {}                                              # camera name -> was it connected last time?
        self.drops = {}                                              # camera name -> how many times it dropped
        self.rumbleUntil = 0.0                                       # keep rumbling until this time
        self.rumbleKind = GenericHID.RumbleType.kBothRumble   # both sides of the controller
        self.autoCommand = None                                      # no auto yet (None = nothing)

    def robotPeriodic(self) -> None:                                 # runs 50 times a second, in every mode
        now = wpilib.Timer.getFPGATimestamp()                        # the time now, in seconds
        for name in self.vision.cameraNames():                       # repeat for each camera
            up = self.vision.isConnected(name)                       # connected right now?
            was = self.wasUp.get(name, up)                           # connected last time? (first time: same as now)
            if was and not up:                                       # it just dropped out:
                self.drops[name] = self.drops.get(name, 0) + 1       # count it
                self.rumbleUntil = now + RUMBLE_S                    # and rumble for a while
                print(f"CAMERA LOST: {name} (drop number {self.drops[name]})")
            if up and not was:                                       # it just came back:
                print(f"Camera back: {name}")
            self.wasUp[name] = up                                    # remember for next time
        amount = 1.0 if now < self.rumbleUntil else 0.0              # full rumble while the timer runs
        self.controller.setRumble(self.rumbleKind, amount)           # set how hard it shakes

    def makeAuto(self):                                              # builds what autonomous will do
        return None                                                  # None = no auto

    def autonomousInit(self) -> None:                                # runs once when enabled in Autonomous
        self.autoCommand = self.makeAuto()                           # build the auto (makeAuto, above)
        if self.autoCommand is not None:                             # if there is an auto...
            scheduler = commands2.CommandScheduler.getInstance()     # the part that runs commands
            scheduler.schedule(self.autoCommand)                     # start the auto

    def teleopInit(self) -> None:                                    # runs once when enabled in Teleoperated
        if self.autoCommand is not None:                             # if an auto is still running...
            self.autoCommand.cancel()                                # stop the auto: the driver takes over

    def testInit(self) -> None:                                      # runs once when enabled in Test
        commands2.CommandScheduler.getInstance().cancelAll()         # stop every command that is running

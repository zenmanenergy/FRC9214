#!/usr/bin/env python3
"""
EXAMPLE: Rumble when the tag is centered

The controller rumbles while the front camera sees a tag nearly dead center, so a
driver who is lining up by hand knows when to stop turning. Drive with the sticks.

Setup first: VISION_ENABLED = True in robot_settings.py, remove the # before
photonlibpy in pyproject.toml, run py -m robotpy sync, then deploy. The camera
names in robot_settings.py (CAMERAS) must match PhotonVision's exactly.

To use this example: copy this file over robot.py in the project folder
(the file next to robot_settings.py), then deploy: py -m robotpy deploy

The comments on the right explain each line. Python ignores everything
after a # sign, so they don't change what the code does.
"""

import commands2                                                     # command-based robot library
from commands2.button import CommandXboxController                   # an Xbox controller with buttons
from wpilib.interfaces import GenericHID                             # for the rumble types

import robot_settings                                                # load robot_settings.py (your robot's settings)
from easyswerve import Drivetrain                                    # the swerve drivetrain (4 modules)

CAMERA = "front"                                                     # which camera to use (its name in robot_settings.py)
CENTERED_DEG = 3.0                                                   # "centered" = within this many degrees


class MyRobot(commands2.TimedCommandRobot):                          # our robot: runs 50 times a second
    def robotInit(self) -> None:                                     # runs ONCE, when the robot code starts
        self.drivetrain = Drivetrain()                               # make the drivetrain (uses robot_settings.py)
        port = robot_settings.CONTROLLER_PORT                        # Driver Station USB slot (usually 0)
        self.controller = CommandXboxController(port)                # the driver's Xbox controller
        self.drivetrain.driveWithController(self.controller)         # left stick drives, right stick turns
        self.vision = self.drivetrain.vision                         # the cameras (set up from robot_settings.py)
        self.rumbleKind = GenericHID.RumbleType.kBothRumble   # both sides of the controller
        self.autoCommand = None                                      # no auto yet (None = nothing)

    def robotPeriodic(self) -> None:                                 # runs 50 times a second, in every mode
        tag = self.vision.target(CAMERA)                             # what the camera sees now (None = no tag)
        centered = tag is not None and abs(tag.getYaw()) < CENTERED_DEG  # a tag, close to the middle?
        amount = 0.5 if centered else 0.0                            # half rumble when centered, else off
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

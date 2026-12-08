#!/usr/bin/env python3
"""
EXAMPLE: Aim with the front or the back camera

Hold A to aim the robot's front camera at a tag, or hold B to aim the back camera
at a tag. The same function does both: you tell it which camera to use.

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

import robot_settings                                                # load robot_settings.py (your robot's settings)
from easyswerve import Drivetrain                                    # the swerve drivetrain (4 modules)

AIM_GAIN = 0.01                                                      # turn speed per degree the tag is off center


class MyRobot(commands2.TimedCommandRobot):                          # our robot: runs 50 times a second
    def robotInit(self) -> None:                                     # runs ONCE, when the robot code starts
        self.drivetrain = Drivetrain()                               # make the drivetrain (uses robot_settings.py)
        port = robot_settings.CONTROLLER_PORT                        # Driver Station USB slot (usually 0)
        self.controller = CommandXboxController(port)                # the driver's Xbox controller
        self.drivetrain.driveWithController(self.controller)         # left stick drives, right stick turns
        self.vision = self.drivetrain.vision                         # the cameras (set up from robot_settings.py)
        front = commands2.RunCommand(lambda: self.aimWith("front"), self.drivetrain)   # aim using the front camera
        back = commands2.RunCommand(lambda: self.aimWith("back"), self.drivetrain)     # aim using the back camera
        self.controller.a().whileTrue(front)                         # hold A: front camera aims
        self.controller.b().whileTrue(back)                          # hold B: back camera aims
        self.autoCommand = None                                      # no auto yet (None = nothing)

    def aimWith(self, cameraName) -> None:                           # turn so this camera points at its tag
        self.drivetrain.drive(0, 0, self.aimTurn(cameraName), False)

    def aimTurn(self, cameraName) -> float:                          # turn speed that centers the tag
        tag = self.vision.target(cameraName)                         # what the camera sees now (None = no tag)
        if tag is None:
            return 0.0                                               # no tag in sight: don't turn
        turn = -tag.getYaw() * AIM_GAIN                              # yaw + = tag right of center, so turn right (-)
        return max(-0.3, min(0.3, turn))                             # limit to 30 % turning speed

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

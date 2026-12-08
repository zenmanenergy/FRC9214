#!/usr/bin/env python3
"""
EXAMPLE: Show what the cameras see on the dashboard

Publish, for each camera, the tag numbers it sees and the yaw, pitch and size
of the best tag, to the dashboard (Elastic) under Vision Example/. Watch the
numbers change as you move a tag in front of a camera.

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

import robot_settings                                                # load robot_settings.py (your robot's settings)
from easyswerve import Drivetrain                                    # the swerve drivetrain (4 modules)

PREFIX = "Vision Example/"                                           # the dashboard folder these numbers go in


class MyRobot(commands2.TimedCommandRobot):                          # our robot: runs 50 times a second
    def robotInit(self) -> None:                                     # runs ONCE, when the robot code starts
        self.drivetrain = Drivetrain()                               # make the drivetrain (uses robot_settings.py)
        port = robot_settings.CONTROLLER_PORT                        # Driver Station USB slot (usually 0)
        self.controller = CommandXboxController(port)                # the driver's Xbox controller
        self.drivetrain.driveWithController(self.controller)         # left stick drives, right stick turns
        self.vision = self.drivetrain.vision                         # the cameras (set up from robot_settings.py)
        self.board = wpilib.SmartDashboard                           # a shorter name for the dashboard
        self.autoCommand = None                                      # no auto yet (None = nothing)

    def robotPeriodic(self) -> None:                                 # runs 50 times a second, in every mode
        for name in self.vision.cameraNames():                       # repeat for each camera
            key = PREFIX + name                                      # e.g. "Vision Example/front"
            self.board.putBoolean(key + " connected", self.vision.isConnected(name))
            ids = self.vision.tagsSeen(name)                         # list of tag numbers it sees now
            self.board.putString(key + " tags", ", ".join(str(i) for i in ids) or "none")
            tag = self.vision.target(name)                           # the best tag (None = no tag)
            self.board.putNumber(key + " yaw (deg)", tag.getYaw() if tag else 0.0)
            self.board.putNumber(key + " pitch (deg)", tag.getPitch() if tag else 0.0)
            self.board.putNumber(key + " size (% of picture)", tag.getArea() if tag else 0.0)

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

#!/usr/bin/env python3
"""
EXAMPLE: Search for a tag, then aim

Hold A: if the front camera cannot see a tag, the robot spins slowly to look for
one (toward the side where it last saw a tag). As soon as it sees one, it turns
to center it. Let go of A to stop.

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

CAMERA = "front"                                                     # which camera to use (its name in robot_settings.py)
AIM_GAIN = 0.01                                                      # turn speed per degree the tag is off center
SEARCH_SPEED = 0.2                                                   # how fast to spin while searching (fraction)


class MyRobot(commands2.TimedCommandRobot):                          # our robot: runs 50 times a second
    def robotInit(self) -> None:                                     # runs ONCE, when the robot code starts
        self.drivetrain = Drivetrain()                               # make the drivetrain (uses robot_settings.py)
        port = robot_settings.CONTROLLER_PORT                        # Driver Station USB slot (usually 0)
        self.controller = CommandXboxController(port)                # the driver's Xbox controller
        self.drivetrain.driveWithController(self.controller)         # left stick drives, right stick turns
        self.vision = self.drivetrain.vision                         # the cameras (set up from robot_settings.py)
        self.searchWay = 1.0                                         # +1 = search counterclockwise, -1 = clockwise
        seek = commands2.RunCommand(self.seekAndAim, self.drivetrain)    # a command: seekAndAim() every loop
        self.controller.a().whileTrue(seek)                          # hold A: search, then aim
        self.autoCommand = None                                      # no auto yet (None = nothing)

    def seekAndAim(self) -> None:                                    # every loop while A is held
        tag = self.vision.target(CAMERA)                             # what the camera sees now
        if tag is None:                                              # nothing in sight: spin to look
            self.drivetrain.drive(0, 0, SEARCH_SPEED * self.searchWay, False)
            return
        self.searchWay = -1.0 if tag.getYaw() > 0 else 1.0           # tag was on the right? look right (clockwise) next time
        self.drivetrain.drive(0, 0, self.aimTurn(CAMERA), False)     # center the tag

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

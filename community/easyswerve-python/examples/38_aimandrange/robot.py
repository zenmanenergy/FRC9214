#!/usr/bin/env python3
"""
EXAMPLE: Aim at a tag and hold a distance

Hold A and the robot turns to point at an AprilTag AND drives forward or
backward to stay GOAL_M away from it. The left stick is ignored while A is held.
Move the tag (or walk the robot) and it follows.

Setup first: VISION_ENABLED = True in robot_settings.py, remove the # before
photonlibpy in pyproject.toml, run py -m robotpy sync, then deploy. The camera
names in robot_settings.py (CAMERAS) must match PhotonVision's exactly.

To use this example: copy this file over robot.py in the project folder
(the file next to robot_settings.py), then deploy: py -m robotpy deploy

The comments on the right explain each line. Python ignores everything
after a # sign, so they don't change what the code does.
"""

import math                                                          # math functions (tan, radians)
import commands2                                                     # command-based robot library
from commands2.button import CommandXboxController                   # an Xbox controller with buttons

import robot_settings                                                # load robot_settings.py (your robot's settings)
from easyswerve import Drivetrain                                    # the swerve drivetrain (4 modules)

CAMERA = "front"                                                     # which camera to use (its name in robot_settings.py)
AIM_GAIN = 0.01                                                      # turn speed per degree the tag is off center
RANGE_GAIN = 0.4                                                     # drive speed per meter too far or too close
GOAL_M = 1.5                                                         # how far from the tag to stay (meters)


class MyRobot(commands2.TimedCommandRobot):                          # our robot: runs 50 times a second
    def robotInit(self) -> None:                                     # runs ONCE, when the robot code starts
        self.drivetrain = Drivetrain()                               # make the drivetrain (uses robot_settings.py)
        port = robot_settings.CONTROLLER_PORT                        # Driver Station USB slot (usually 0)
        self.controller = CommandXboxController(port)                # the driver's Xbox controller
        self.drivetrain.driveWithController(self.controller)         # left stick drives, right stick turns
        self.vision = self.drivetrain.vision                         # the cameras (set up from robot_settings.py)
        followTag = commands2.RunCommand(self.follow, self.drivetrain)   # a command: follow() every loop
        self.controller.a().whileTrue(followTag)                     # hold A: aim and hold the distance
        self.autoCommand = None                                      # no auto yet (None = nothing)

    def follow(self) -> None:                                        # every loop while A is held
        tag = self.vision.target(CAMERA)                             # what the camera sees now
        if tag is None:                                              # no tag in sight:
            self.drivetrain.drive(0, 0, 0, False)                    # stand still
            return
        meters = self.distanceTo(CAMERA, tag)                        # how far away it is
        turn = self.aimTurn(CAMERA)                                  # turn to center it
        forward = 0.0
        if meters is not None:
            error = meters - GOAL_M                                  # + = too far, - = too close
            forward = max(-0.3, min(0.3, error * RANGE_GAIN))       # drive toward the goal distance, gently
        self.drivetrain.drive(forward, 0, turn, False)               # False = relative to the robot

    def aimTurn(self, cameraName) -> float:                          # turn speed that centers the tag
        tag = self.vision.target(cameraName)                         # what the camera sees now (None = no tag)
        if tag is None:
            return 0.0                                               # no tag in sight: don't turn
        turn = -tag.getYaw() * AIM_GAIN                              # yaw + = tag right of center, so turn right (-)
        return max(-0.3, min(0.3, turn))                             # limit to 30 % turning speed

    def distanceTo(self, cameraName, tag):                           # meters from the camera to the tag, or None
        cam = None                                                   # find this camera's settings
        for c in robot_settings.CAMERAS:                             # (its height and tilt)
            if c.name == cameraName:
                cam = c
        layout = self.vision.layout                                  # the field's tag map
        if cam is None or layout is None:
            return None                                              # vision is off or the name is wrong
        tagPose = layout.getTagPose(tag.getFiducialId())             # where this tag is (3D)
        if tagPose is None:
            return None
        rise = tagPose.Z() - cam.up_m                                # how much higher the tag is than the lens
        angle = math.radians(cam.tilt_up_deg + tag.getPitch())       # how far above level the camera sees it
        if angle < 0.02:                                             # nearly level: the math blows up
            return None
        return rise / math.tan(angle)                                # distance along the floor (m)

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

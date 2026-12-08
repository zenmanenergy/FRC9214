#!/usr/bin/env python3
"""
EXAMPLE: How far away is the tag?

Print how far each AprilTag is from the front camera: its number, how far
left or right it is in the picture (yaw), how far up (pitch), and the distance
worked out from the pitch and the camera's height and tilt. Compare the
distance with a tape measure. Disabled is fine: nothing moves unless you drive.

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
import wpilib                                                        # WPILib: the library all FRC robots use
from commands2.button import CommandXboxController                   # an Xbox controller with buttons

import robot_settings                                                # load robot_settings.py (your robot's settings)
from easyswerve import Drivetrain                                    # the swerve drivetrain (4 modules)

CAMERA = "front"                                                     # which camera to use (its name in robot_settings.py)


class MyRobot(commands2.TimedCommandRobot):                          # our robot: runs 50 times a second
    def robotInit(self) -> None:                                     # runs ONCE, when the robot code starts
        self.drivetrain = Drivetrain()                               # make the drivetrain (uses robot_settings.py)
        port = robot_settings.CONTROLLER_PORT                        # Driver Station USB slot (usually 0)
        self.controller = CommandXboxController(port)                # the driver's Xbox controller
        self.drivetrain.driveWithController(self.controller)         # left stick drives, right stick turns
        self.vision = self.drivetrain.vision                         # the cameras (set up from robot_settings.py)
        self.lastPrint = 0.0                                         # when we last printed
        self.autoCommand = None                                      # no auto yet (None = nothing)

    def robotPeriodic(self) -> None:                                 # runs 50 times a second, in every mode
        now = wpilib.Timer.getFPGATimestamp()                        # the time now, in seconds
        if now - self.lastPrint < 0.5:                               # printed less than half a second ago?
            return                                                   # then wait
        self.lastPrint = now
        tag = self.vision.target(CAMERA)                             # the best tag the camera sees (None = no tag)
        if tag is None:
            print(f"{CAMERA}: no tag")
            return
        meters = self.distanceTo(CAMERA, tag)                        # distance from pitch (None = can't work it out)
        text = "?" if meters is None else f"{meters:.2f} m"
        print(f"{CAMERA}: tag {tag.getFiducialId()}  yaw {tag.getYaw():+.1f}  pitch {tag.getPitch():+.1f}  distance {text}")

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

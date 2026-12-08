#!/usr/bin/env python3
"""
EXAMPLE: How much does the robot trust the cameras?

Print the table the position filter uses to decide how much to trust a camera:
the farther the tag, the less trust, and two or more tags are trusted more than
one. Then, while you hold a tag in front of the camera, print the trust that
camera would get right now.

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

from easyswerve.vision import filters                               # the trust rules (easyswerve/vision/filters.py)

CAMERA = "front"                                                     # which camera to use (its name in robot_settings.py)


class MyRobot(commands2.TimedCommandRobot):                          # our robot: runs 50 times a second
    def robotInit(self) -> None:                                     # runs ONCE, when the robot code starts
        self.drivetrain = Drivetrain()                               # make the drivetrain (uses robot_settings.py)
        port = robot_settings.CONTROLLER_PORT                        # Driver Station USB slot (usually 0)
        self.controller = CommandXboxController(port)                # the driver's Xbox controller
        self.drivetrain.driveWithController(self.controller)         # left stick drives, right stick turns
        self.vision = self.drivetrain.vision                         # the cameras (set up from robot_settings.py)
        self.lastPrint = 0.0                                         # when we last printed
        print("distance  1 tag (+-m)  2 tags (+-m)")                 # the table, printed once at startup
        for meters in (1.0, 2.0, 3.0, 4.0, 5.0):                     # try these distances
            one = filters.stdDevs(1, meters)[0]                      # trust numbers for one tag (x, y, heading)
            two = filters.stdDevs(2, meters)[0]                      # and for two tags
            print(f"{meters:5.1f} m    {one:8.3f}      {two:8.3f}")
        self.autoCommand = None                                      # no auto yet (None = nothing)

    def robotPeriodic(self) -> None:                                 # runs 50 times a second, in every mode
        now = wpilib.Timer.getFPGATimestamp()                        # the time now, in seconds
        if now - self.lastPrint < 1.0:                               # printed less than a second ago?
            return                                                   # then wait
        self.lastPrint = now
        ids = self.vision.tagsSeen(CAMERA)                           # the tags the camera sees now
        tag = self.vision.target(CAMERA)                             # the best one
        if tag is None:
            return
        meters = self.distanceTo(CAMERA, tag)                        # how far away
        if meters is None:
            return
        xy = filters.stdDevs(len(ids), meters)[0]                    # the trust this view would get
        print(f"{len(ids)} tag(s) at {meters:.2f} m: position trusted to about +-{xy:.3f} m")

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

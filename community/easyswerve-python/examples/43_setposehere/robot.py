#!/usr/bin/env python3
"""
EXAMPLE: Tell the robot where it is, using a tag

Put the robot exactly GOAL_M in front of a tag, facing it, then press Y (it works
while the robot is disabled). The robot's position is set to that spot on the
field map. After that, driveTo, paths and the dashboard position all start
from the right place, even on a practice floor. Example 35 needs this.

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

TAG_ID = None                                                        # which tag; None = the first tag on the field
GOAL_M = 1.0                                                         # how far in front of the tag you put the robot (m)


class MyRobot(commands2.TimedCommandRobot):                          # our robot: runs 50 times a second
    def robotInit(self) -> None:                                     # runs ONCE, when the robot code starts
        self.drivetrain = Drivetrain()                               # make the drivetrain (uses robot_settings.py)
        port = robot_settings.CONTROLLER_PORT                        # Driver Station USB slot (usually 0)
        self.controller = CommandXboxController(port)                # the driver's Xbox controller
        self.drivetrain.driveWithController(self.controller)         # left stick drives, right stick turns
        self.vision = self.drivetrain.vision                         # the cameras (set up from robot_settings.py)
        here = commands2.InstantCommand(self.setPoseHere).ignoringDisable(True)  # works even while disabled
        self.controller.y().onTrue(here)                             # press Y to run it
        self.autoCommand = None                                      # no auto yet (None = nothing)

    def setPoseHere(self) -> None:                                   # tell the drivetrain where we are
        spot = self.vision.poseInFrontOfTag(TAG_ID, GOAL_M)          # the spot GOAL_M in front of the tag
        if spot is None:                                             # vision is off
            print("Vision is off: set VISION_ENABLED = True in robot_settings.py")
            return
        before = self.drivetrain.getPose()                           # where the robot thought it was
        self.drivetrain.resetOdometry(spot)                          # now it knows
        print(f"Position was ({before.X():.2f}, {before.Y():.2f}), now ({spot.X():.2f}, {spot.Y():.2f})")
        print(f"Heading is now {spot.rotation().degrees():.0f} degrees")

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

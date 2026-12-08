#!/usr/bin/env python3
"""
EXAMPLE: Search, aim, then drive to the tag

An auto in four steps: spin slowly until a front-camera tag is seen, aim at it,
then drive to a spot GOAL_M in front of it using the field map (like example 35).
Needs the robot's position to be right: use example 43 first.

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
from easyswerve import Autos, Drivetrain                             # drivetrain, and PathPlanner autos

CAMERA = "front"                                                     # which camera to use (its name in robot_settings.py)
AIM_GAIN = 0.01                                                      # turn speed per degree the tag is off center
GOAL_M = 1.0                                                         # how far in front of the tag to stop (meters)


class MyRobot(commands2.TimedCommandRobot):                          # our robot: runs 50 times a second
    def robotInit(self) -> None:                                     # runs ONCE, when the robot code starts
        self.drivetrain = Drivetrain()                               # make the drivetrain (uses robot_settings.py)
        port = robot_settings.CONTROLLER_PORT                        # Driver Station USB slot (usually 0)
        self.controller = CommandXboxController(port)                # the driver's Xbox controller
        self.drivetrain.driveWithController(self.controller)         # left stick drives, right stick turns
        self.vision = self.drivetrain.vision                         # the cameras (set up from robot_settings.py)
        self.autos = Autos(self.drivetrain)                          # PathPlanner: plans the path to the tag
        self.autoCommand = None                                      # no auto yet (None = nothing)

    def sees(self) -> bool:                                          # True while the camera sees any tag
        return self.vision.target(CAMERA) is not None

    def spin(self) -> None:                                          # turn slowly, looking
        self.drivetrain.drive(0, 0, 0.2, False)

    def aim(self) -> None:                                           # center the tag
        self.drivetrain.drive(0, 0, self.aimTurn(CAMERA), False)

    def centered(self) -> bool:                                      # True when the tag is nearly in the middle
        tag = self.vision.target(CAMERA)
        return tag is not None and abs(tag.getYaw()) < 2.0

    def aimTurn(self, cameraName) -> float:                          # turn speed that centers the tag
        tag = self.vision.target(cameraName)                         # what the camera sees now (None = no tag)
        if tag is None:
            return 0.0                                               # no tag in sight: don't turn
        turn = -tag.getYaw() * AIM_GAIN                              # yaw + = tag right of center, so turn right (-)
        return max(-0.3, min(0.3, turn))                             # limit to 30 % turning speed

    def makeAuto(self):                                              # builds what autonomous will do
        goal = self.vision.poseInFrontOfTag(None, GOAL_M)            # the spot in front of the first tag
        if goal is None:                                             # vision is off: nothing to do
            print("Vision is off: set VISION_ENABLED = True in robot_settings.py")
            return None
        x, y = goal.X(), goal.Y()                                    # the goal's position (m)
        facing = goal.rotation().degrees()                           # and which way to face
        look = commands2.RunCommand(self.spin, self.drivetrain).until(self.sees)        # 1. spin until a tag is seen
        center = commands2.RunCommand(self.aim, self.drivetrain).until(self.centered)   # 2. aim at it
        return commands2.SequentialCommandGroup(                     # these run one after another:
            look.withTimeout(8.0),                                   # 1. (give up after 8 s)
            center.withTimeout(3.0),                                 # 2. (give up after 3 s)
            commands2.PrintCommand("Found the tag: driving to it"),  # 3. say so
            self.autos.driveTo(x, y, facing, maxSpeedMps=1.0),       # 4. drive to the spot, slowly
        )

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

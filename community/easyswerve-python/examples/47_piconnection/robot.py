#!/usr/bin/env python3
"""
EXAMPLE: Is the Orange Pi connected, and does the robot see its cameras?

The Orange Pi runs PhotonVision, which finds AprilTags and publishes the
results on the robot's network (NetworkTables). The roboRIO reads them. If
anything between the two is wrong (Pi off, wrong camera name, wrong
network), this tells you which part, in plain words.

Every second it checks, and it prints only when something changes:
  1. Which computers are connected to the robot network (the Pi should be one).
  2. Which camera names the Pi publishes.
  3. For each camera in robot_settings.py: is its name on the Pi, is it
     sending pictures, and which tags does it see.

It works while the robot is disabled. You do not need to enable it.

Setup first: VISION_ENABLED = True in robot_settings.py, remove the # before
photonlibpy in pyproject.toml, run py -m robotpy sync, then deploy.

To use this example: copy this file over robot.py in the project folder
(the file next to robot_settings.py), then deploy: py -m robotpy deploy

The comments on the right explain each line. Python ignores everything
after a # sign, so they don't change what the code does.
"""

import commands2                                                    # command-based robot library
import ntcore                                                       # NetworkTables: how the Pi and the roboRIO talk
import wpilib                                                       # WPILib: the library all FRC robots use

import robot_settings                                               # load robot_settings.py (your robot's settings)
from easyswerve import Drivetrain                                   # the swerve drivetrain (4 modules)

CHECK_EVERY_S = 1.0                                                 # how often to check, in seconds


class MyRobot(commands2.TimedCommandRobot):                         # our robot: runs 50 times a second
    def robotInit(self) -> None:                                    # runs ONCE, when the robot code starts
        self.drivetrain = Drivetrain()                              # make the drivetrain (uses robot_settings.py)
        self.vision = self.drivetrain.vision                        # the cameras (set up from robot_settings.py)
        self.nt = ntcore.NetworkTableInstance.getDefault()          # the robot's network tables
        self.lastCheck = 0.0                                        # when we last checked
        self.lastReport = None                                      # what we last printed, so we only print changes
        wanted = [c.name for c in robot_settings.CAMERAS]           # camera names this robot code expects
        print(f"Robot code expects cameras named: {wanted}")        # so students can compare with the Pi's page
        print(f"Vision status: {self.vision.status}")               # is vision even switched on?

    def robotPeriodic(self) -> None:                                # runs 50 times a second, in every mode
        now = wpilib.Timer.getFPGATimestamp()                       # the time now, in seconds
        if now - self.lastCheck < CHECK_EVERY_S:                    # checked less than a second ago?
            return                                                  # then wait
        self.lastCheck = now
        lines = self.buildReport()                                  # ask what is connected right now
        if lines != self.lastReport:                                # different from last time?
            self.lastReport = lines                                 # remember it
            print("---- Pi connection check ----")                  # a heading, so changes are easy to spot
            for line in lines:                                      # print each line of the report
                print(line)

    def buildReport(self) -> list:                                  # makes the list of lines to print
        lines = []                                                  # start with an empty list
        if not self.vision.cameraNames():                           # the robot code is not using any camera?
            lines.append(f"0. Vision is OFF in the robot code: {self.vision.status}")
        clients = [                                                 # every computer on the robot network
            f"{c.remote_id} ({c.remote_ip})" for c in self.nt.getConnections()
        ]
        lines.append(f"1. Computers on the robot network: {clients if clients else 'none'}")
        published = sorted(self.nt.getTable("photonvision").getSubTables())  # camera names the Pi publishes
        if published:                                               # the Pi is sending something:
            lines.append(f"2. Camera names the Pi publishes: {published}")
        else:                                                       # nothing from the Pi:
            lines.append("2. The Pi publishes NO cameras: it is off, not on this network, or PhotonVision is not running")
        for cam in robot_settings.CAMERAS:                          # now check each camera we expect
            name = cam.name                                         # for example "front"
            if name not in published:                               # the Pi does not publish that name?
                lines.append(f"3. {name}: NOT on the Pi. Names must match exactly, capital letters too")
            elif not self.vision.isConnected(name):                 # published, but no pictures arriving?
                lines.append(f"3. {name}: name found, but no pictures. Camera unplugged, or version mismatch")
            else:                                                   # all good so far:
                tags = self.vision.tagsSeen(name)                   # tag numbers it sees now
                seen = f"sees tags {tags}" if tags else "sees no tags"
                lines.append(f"3. {name}: connected, {seen}")
        return lines                                                # give the lines back to robotPeriodic

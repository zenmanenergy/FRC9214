# Examples

Each folder has a robot.py that shows one idea, and a README.md that explains it. You do not have to do them in order, and you do not have to have done any other example first: every README lists what you need before you start, gives the exact steps for Windows, says what you should see, and ends with code changes to try (with the answers hidden until you click "Explain this in detail", so you and a partner can discuss first).

What each README contains:

| Section | What it's for |
|---|---|
| What it does | one paragraph |
| Before you start | what must be done or plugged in, and the equipment (tape measure, tape, stopwatch) |
| Steps | A: put the code on the robot; B: run it, including what to measure and what to look at |
| Write down | a table for your measurements: this is your evidence that it worked |
| What you should see | the expected result, and what to check if you don't see it |
| The code to look at, Key ideas | how it works |
| Change the code | 2 or 3 changes to try, with hidden explanations |

## Try an example on the robot

The README of each example has all of this in detail. The short version:

1. Open the project folder (the one with robot_settings.py and robot.py) in VS Code, and open the terminal with Ctrl and the backtick key.
2. Copy the example over your robot.py (use the example's own folder name):

```
copy examples\02_driveforward\robot.py robot.py
```

3. Turn the robot on, connect the laptop to its Wi-Fi (or USB), and deploy:

```
py -m robotpy deploy
```

4. Clear space around the robot, have someone ready to disable (Enter disables, space bar is the emergency stop), then enable in the mode the example's README says.

To go back to the start: copy examples\01_basic\robot.py over robot.py and deploy.

No robot? Many examples also run in the simulator: copy the example the same way and run py -m robotpy sim. The tape-measure steps need the real robot.

Every example's auto uses gentle speeds and keeps its moves on the practice carpet (CARPET_LENGTH_M and CARPET_WIDTH_M in robot_settings.py; set CARPET_LENGTH_M = None on a big floor). Start the robot in the middle of the carpet, facing the long way, unless the example's README says otherwise.

## Setup: do these first, in order (00_00 to 00_11)

On a new robot, or after rebuilding a module, go through these before driving. They check every motor and sensor one at a time, then tune and calibrate. Each step's README has the exact steps for the robot, and ends with which step is next.

| Step | Folder | What it does | Robot |
|---|---|---|---|
| 0 | [00_00_robotsettings](00_00_robotsettings/README.md) | the robot's parts, the tools, filling in robot_settings.py, first deploy | disabled |
| 1 | [00_01_checkup](00_01_checkup/README.md) | check every SPARK MAX, encoder, the navX and the settings | disabled |
| 2 | [00_02_encodersbyhand](00_02_encodersbyhand/README.md) | turn wheels by hand: right encoder, right direction? | disabled |
| 3 | [00_03_steeronebyone](00_03_steeronebyone/README.md) | each steering motor alone: motor and encoder agree? | on blocks |
| 4 | [00_04_zerosteering](00_04_zerosteering/README.md) | zero the steering with the hex keys | disabled |
| 5 | [00_05_steeringangles](00_05_steeringangles/README.md) | all four wheels to the same angles, in sync? | on blocks |
| 6 | [00_06_driveonebyone](00_06_driveonebyone/README.md) | each drive motor alone: forward? same speed? | on blocks |
| 7 | [00_07_zieglernichols](00_07_zieglernichols/README.md) | tune the steering PID (Ziegler-Nichols) | on the floor |
| 8 | [00_08_autotunedrive](00_08_autotunedrive/README.md) | tune the drive motors (drives as far as the carpet allows) | on the floor, Test mode |
| 9 | [00_09_gyrocheck](00_09_gyrocheck/README.md) | check the gyro: calibrating, drift, turning test | on the floor |
| 10 | [00_10_wheeldiameter](00_10_wheeldiameter/README.md) | measure the real wheel size so distances are right | on the floor |
| 11 | [00_11_autotuneposition](00_11_autotuneposition/README.md) | tune the PID that drives to a spot and turns to a heading | on the floor, Test mode |


## Start here

| # | Folder | What it shows |
|---|---|---|
| 01 | [01_basic](01_basic/README.md) | the starting robot: drive, 2 buttons, PathPlanner autos |

## Simple autos (enable in Autonomous)

| # | Folder | What it shows |
|---|---|---|
| 02 | [02_driveforward](02_driveforward/README.md) | drive forward for 2 seconds |
| 03 | [03_drivebackward](03_drivebackward/README.md) | drive backward |
| 04 | [04_strafe](04_strafe/README.md) | slide sideways |
| 05 | [05_spin](05_spin/README.md) | spin in place |
| 06 | [06_diagonal](06_diagonal/README.md) | drive at an angle |
| 07 | [07_arc](07_arc/README.md) | drive in a curve |
| 08 | [08_square](08_square/README.md) | a square: commands one after another |
| 09 | [09_waitthendrive](09_waitthendrive/README.md) | wait, then drive |
| 10 | [10_printmessages](10_printmessages/README.md) | print messages while the auto runs |
| 11 | [11_backandforth](11_backandforth/README.md) | repeat a move |
| 12 | [12_drivedistance](12_drivedistance/README.md) | drive exactly 2 meters |
| 13 | [13_turntoangle](13_turntoangle/README.md) | turn to face 90 degrees |
| 14 | [14_lshape](14_lshape/README.md) | drive, turn a corner, drive |
| 15 | [15_stopandlock](15_stopandlock/README.md) | drive, then lock the wheels |
| 16 | [16_autochooser](16_autochooser/README.md) | pick an auto from a dashboard list |

## PathPlanner autos

| # | Folder | What it shows |
|---|---|---|
| 17 | [17_pathplannerauto](17_pathplannerauto/README.md) | run one auto from the PathPlanner app |
| 18 | [18_drivepath](18_drivepath/README.md) | drive one path |
| 19 | [19_paththenturn](19_paththenturn/README.md) | a path, then a turn |
| 20 | [20_namedcommands](20_namedcommands/README.md) | autos that run your commands by name |

## Buttons and driving (enable in Teleoperated, needs a controller)

| # | Folder | What it shows |
|---|---|---|
| 21 | [21_buttons](21_buttons/README.md) | more buttons: stop, lock, face a direction |
| 22 | [22_dpadturn](22_dpadturn/README.md) | point the robot with the D-pad |
| 23 | [23_robotrelative](23_robotrelative/README.md) | drive like a remote-control car |
| 24 | [24_slowmode](24_slowmode/README.md) | hold a trigger to drive slowly |
| 25 | [25_drivetopoint](25_drivetopoint/README.md) | hold A: drive itself to a spot |
| 26 | [26_pathbutton](26_pathbutton/README.md) | hold A: line up and drive a path |
| 27 | [27_rumble](27_rumble/README.md) | make the controller rumble |
| 28 | [28_twocontrollers](28_twocontrollers/README.md) | driver and operator controllers |

## Dashboard

| # | Folder | What it shows |
|---|---|---|
| 29 | [29_dashboard](29_dashboard/README.md) | show the robot's position and heading |

## Mechanisms

| # | Folder | What it shows |
|---|---|---|
| 30 | [30_motor](30_motor/README.md) | spin one motor with a button |
| 31 | [31_intake](31_intake/README.md) | an intake: a subsystem, buttons, and an auto |

## Vision (PhotonVision on the Orange Pi, two cameras)

Each README lists exactly what to set up first (VISION_ENABLED = True in robot_settings.py, the # before photonlibpy in pyproject.toml, py -m robotpy sync, and PhotonVision on the Orange Pi with matching camera names). Do 32 first: it checks the cameras. Then the rest in any order, except that 35 and 45 want the robot's position set by 43.

| # | Folder | What it shows |
|---|---|---|
| 32 | [32_visionstatus](32_visionstatus/README.md) | what each camera sees, and where the position comes from |
| 33 | [33_visionvsodometry](33_visionvsodometry/README.md) | wheels-only position vs. camera-corrected position |
| 34 | [34_aimattag](34_aimattag/README.md) | hold A: turn to face an AprilTag |
| 35 | [35_drivetotag](35_drivetotag/README.md) | hold A: drive to a spot 1 m in front of a tag |
| 37 | [37_tagdistance](37_tagdistance/README.md) | how far away is the tag? (measure and compare with a tape) |
| 38 | [38_aimandrange](38_aimandrange/README.md) | hold A: aim at a tag and keep 1.5 m from it |
| 39 | [39_seektag](39_seektag/README.md) | hold A: search for a tag, then aim |
| 40 | [40_tagrumble](40_tagrumble/README.md) | the controller rumbles when the tag is centered |
| 41 | [41_visiondashboard](41_visiondashboard/README.md) | show what the cameras see on the dashboard |
| 42 | [42_choosecamera](42_choosecamera/README.md) | aim with the front or the back camera |
| 43 | [43_setposehere](43_setposehere/README.md) | tell the robot where it is, using a tag |
| 44 | [44_trustlevels](44_trustlevels/README.md) | how much does the robot trust the cameras? |
| 45 | [45_scanthendrive](45_scanthendrive/README.md) | an auto: search, aim, drive to the tag |
| 46 | [46_cameraalert](46_cameraalert/README.md) | the controller rumbles when a camera drops out |
| 47 | [47_piconnection](47_piconnection/README.md) | is the Orange Pi connected, and do the camera names match? (do this before the other vision examples) |

## Driving straight

| # | Folder | What it shows |
|---|---|---|
| 36 | [36_headinghold](36_headinghold/README.md) | heading hold: the gyro keeps the robot facing the same way while it drives |

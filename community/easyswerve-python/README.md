# Swerve Robot

Code for a swerve drive robot built from REV EasySwerve modules, written in Python with RobotPy. A swerve drive has four wheels that can each spin AND turn, so the robot can drive in any direction without turning first.

You do not need to have used this project, Python or RobotPy before. Each section below says what you need first, and every example in the examples folder can be done on its own.

## Contents

1. [The files you work with](#the-files-you-work-with)
2. [What to install first (once per laptop)](#what-to-install-first-once-per-laptop)
3. [Day 1: Run the robot in the simulator](#day-1-run-the-robot-in-the-simulator)
4. [Day 2: Change what a button does](#day-2-change-what-a-button-does)
5. [Day 3: Draw an auto](#day-3-draw-an-auto)
6. [Day 4: Set up the real robot](#day-4-set-up-the-real-robot)
7. [Words you will see](#words-you-will-see)
8. [If something goes wrong](#if-something-goes-wrong)
9. [More](#more)

## The files you work with

| File | What it's for |
|---|---|
| robot.py | what the controller buttons do, and which commands autos can use |
| robot_settings.py | your robot's wiring and size (CAN IDs, ports, measurements) |
| deploy/pathplanner/ | autos, drawn in the PathPlanner app |
| examples/ | small robot.py files that each show one idea, plus the setup steps for a new robot |

Everything else is the library (the easyswerve folder) and support files. You can use it without opening it, the same way you use WPILib.

Every example has its own README.md that explains it from scratch: what you need first, exactly what to do (including the tape-measure and look-at-the-wheel checks), what you should see, and code changes to try. You can start with any example.

## What to install first (once per laptop)

Everything here is for Windows.

1. **Python 3.12 or 3.13 (64-bit)** from python.org. In the installer, tick "Add python.exe to PATH". Skip this if Python is already installed. Check: open a terminal and type py --version.
2. **VS Code** from code.visualstudio.com. This is where you read and edit the code.
3. **This project's folder.** Open it in VS Code with File, Open Folder. The folder you open is the one that contains robot.py and robot_settings.py. This is called "the project folder" everywhere in these docs.
4. **A terminal inside VS Code.** Press Ctrl and the backtick key (the key above Tab). Everything typed in a gray box below goes here, followed by Enter.
5. **RobotPy and this project's libraries.** In the terminal:

```
py -m pip install robotpy
py -m robotpy sync
```

   This needs internet and takes a few minutes.
6. **For the real robot only:** the FRC Game Tools (from NI), which install the Driver Station. The real robot also needs the roboRIO set up for your team number and the radio programmed; your coach or a mentor does this once each season.

## Day 1: Run the robot in the simulator

No robot or controller needed. The simulator is a pretend robot on your laptop.

1. Do "What to install first" above.
2. In the VS Code terminal, start the simulator:

```
py -m robotpy sim
```

3. A window opens. Under Robot State, click **Autonomous**. The robot drives an S-shaped path by itself. Watch it on the Field widget, and look for "Hello from auto!" in the terminal at the end.
4. Click **Disabled** to stop. Close the window to quit.

Have a controller? Plug it in, drag it from System Joysticks onto Joystick slot 0, and click **Teleoperated**. The left stick drives and the right stick turns.

What you should see: a small robot icon on a field drawing, driving about 1.2 m and ending in a different place than it started. If the window does not open, see "If something goes wrong".

## Day 2: Change what a button does

Open robot.py. Each button is two lines inside robotInit: make the command, then pick the button. The comments on the right say what each line does.

```python
lock = self.drivetrain.lockWheels()                         # a command: wheels in an X (hard to push)
self.controller.rightBumper().whileTrue(lock)               # runs while the right bumper is held
```

- the button: rightBumper, leftBumper, a, b, x, y, start, back, leftTrigger, rightTrigger
- when: whileTrue (while held), onTrue (once when pressed), toggleOnTrue (press on, press off)
- what: a command, like lockWheels(), resetHeading(), stop()

Save the file with Ctrl+S after every change, then run the simulator again (py -m robotpy sim). Close the old simulator window first.

### Change the code

Work with a partner. For each one, write down your prediction first, then try it, then open the explanation.

**Exercise 1.** Change rightBumper to leftBumper. Which bumper locks the wheels now?

<details>
<summary>Explain this in detail</summary>

The left bumper locks the wheels and the right bumper does nothing. Every button on the controller is a name you can swap: the first line makes the command, the second line decides which button runs it. Changing the name moves the command to a different button without touching the command itself.

</details>

**Exercise 2.** Change whileTrue to onTrue. Press the button once and let go. What happens to the wheels?

<details>
<summary>Explain this in detail</summary>

The wheels lock when you press and stay locked after you let go, until another command takes over the drivetrain (for example when you push a stick). whileTrue ties the command to the button being held. onTrue starts the command once, when the button goes down, and lets it run until it finishes by itself. lockWheels never finishes on its own, so it keeps going.

</details>

**Exercise 3.** Change lockWheels() to stop() and change rightBumper to a. Press A while the robot is driving.

<details>
<summary>Explain this in detail</summary>

The A button now stops the wheels. stop() is a different command from lockWheels(). A command is just a thing the robot can do. You can attach any command to any button. lockWheels() makes the wheels form an X so the robot is hard to push; stop() only stops them, so the robot can still be pushed.

</details>

More ideas are in examples/: each folder has a robot.py you can copy over this one and deploy to the robot. examples/README.md lists them in order. examples/01_basic/robot.py puts the original back.

## Day 3: Draw an auto

What you need: the PathPlanner app (from the Microsoft Store, or from PathPlanner's page on GitHub) and the dashboard Elastic (installed with the WPILib tools).

1. In PathPlanner, open this project folder (the one containing robot.py).
2. Open the S-Curve path, drag the points, and save.
3. Make a new auto, add your path, and save it.
4. Run the simulator (py -m robotpy sim). Open Elastic, connect it to localhost, and add the **Auto** chooser to a tab. Pick your auto in the chooser and click Autonomous.

Autos can run commands by name. robot.py has one called printHello:

```python
hello = commands2.PrintCommand("Hello from auto!")          # a command that prints a message
self.autos.addCommand("printHello", hello)                  # autos can run it by this name
```

In the PathPlanner app, add a Named Command to an auto and type printHello. The name must match exactly, including capital letters.

What you should see: your auto drives your path on the Field widget and "Hello from auto!" appears in the terminal when it reaches the named command.

## Day 4: Set up the real robot

Before driving a new robot, go through the setup steps in examples/, in order: 00_00_robotsettings to 00_11_autotuneposition. Each one tests one thing (every motor and sensor one at a time, then the zeros, the tuning, the gyro, the wheel size, and last the PID that drives the robot to a spot). Each step's README.md tells you exactly what to do, which things to measure with a tape measure, which things to check by eye, and which line of robot_settings.py to change when something is wrong. Bring a notebook: every step has a table to fill in.

1. Start with step 0 (examples/00_00_robotsettings/README.md): it explains the robot's parts and every line of robot_settings.py, how to measure the robot, and how to deploy for the first time. Not sure about the motor and encoder directions? Leave them; steps 2, 3 and 6 work them out.
2. For each step: copy its robot.py over robot.py. In the VS Code terminal (replace the folder name with the step's folder):

```
copy examples\00_01_checkup\robot.py robot.py
```

3. Turn the robot on, connect the laptop to the robot's Wi-Fi (or USB), and deploy from the VS Code terminal:

```
py -m robotpy deploy
```

4. Follow that step's README, fix what it finds, and go on to the next.
5. When step 11 is done, copy examples\01_basic\robot.py back over robot.py and deploy. Now drive.

Deploy again any time you change robot.py or robot_settings.py. The robot only runs what was last deployed.

Safety, every time the robot is enabled: clear 3 m around it, and keep someone at the laptop with a hand ready on Enter (disable) and the space bar (emergency stop).

## Words you will see

| Word | What it means |
|---|---|
| deploy | copy your code onto the roboRIO so the robot runs it |
| roboRIO | the robot's computer |
| Driver Station | the laptop program that enables and disables the robot and reads the controllers |
| enable / disable | start / stop the robot's motors (Enter disables, space bar is the emergency stop) |
| Teleoperated | the mode where a driver uses a controller |
| Autonomous | the mode where the robot drives itself |
| Test | a mode used for tuning (setup steps 8 and 11) |
| module | one corner of the drivetrain: a wheel that spins and turns |
| CAN ID | the number that tells the roboRIO which motor controller is which |
| encoder | a sensor that measures how far something has turned |
| gyro (navX) | a sensor that measures which way the whole robot faces |
| field-relative | the sticks move the robot relative to the field, not relative to which way it faces |
| PID | a rule that turns an error (how far off) into a correction; P, I and D are its three parts |
| odometry | the robot's own estimate of where it is, from the wheels and the gyro |
| command | one thing the robot can do (drive, wait, lock the wheels) |
| subsystem | a part of the robot (the drivetrain, an intake) that only one command can use at a time |
| AprilTag | a printed black and white square the cameras can recognize and measure |
| PhotonVision | the program on the Orange Pi that finds AprilTags in the camera pictures |

## If something goes wrong

| What you see | What to do |
|---|---|
| py is not recognized | Python is not installed, or "Add python.exe to PATH" was not ticked. Reinstall Python and tick it. |
| py -m robotpy sim does nothing or errors | Run py -m robotpy sync first (needs internet), and check you opened the project folder in VS Code. |
| SyntaxError with a line number | A typo in that line: a missing comma or bracket, or true instead of True. Compare with a working line. |
| Deploy cannot find the robot | The laptop is not on the robot's Wi-Fi (or USB), the robot is off, or the team number is wrong. |
| Robot Code light stays red in the Driver Station | The code crashed on the robot. Read the red error message in the Driver Station or the terminal. |
| An example's behavior looks wrong | Check you copied the right robot.py (copy examples\FOLDER\robot.py robot.py) and deployed again. |

## More

| Where | What |
|---|---|
| examples/ | 12 setup steps (00_00 to 00_11), then 47 small examples, one robot.py each: autos, buttons, dashboard, mechanisms, cameras, heading hold (list in examples/README.md) |
| docs/DRIVETRAIN.md | full drivetrain guide: wiring, calibration, autotune, simulator (for coaches) |
| docs/PATHPLANNER.md | full PathPlanner guide |
| orangepi/ | setting up the Orange Pi (PhotonVision) step by step, with a checklist; then example 47 checks the connection |
| docs/VISION.md | setting up cameras (PhotonVision on the Orange Pi); then try examples 32 to 35 and 37 to 46 |
| py -m robotpy test | runs the automated tests |

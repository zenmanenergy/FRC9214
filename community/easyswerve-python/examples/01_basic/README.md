# 01: Basic robot

## What it does

The starting robot. Everything every robot.py in this folder has in common, plus driving with a controller, two buttons, and autos from the PathPlanner app. Read this one carefully: all the other examples change just one or two parts of it.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- An Xbox controller plugged into the laptop (the Driver Station's USB tab should list it, in slot 0, which is CONTROLLER_PORT in robot_settings.py).

Equipment:

- A tape measure
- Masking tape
- A pen and the table below

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\01_basic\robot.py robot.py
```

   This replaces your robot.py with this example's. Your robot_settings.py is not touched. To put the starting robot back later, run copy examples\01_basic\robot.py robot.py.
4. Turn the robot on and wait about one minute. Connect the laptop to the robot's Wi-Fi (its name starts with your team number), or plug a USB cable from the laptop into the roboRIO.
5. Open the Driver Station. The Communications light and the Robot Code light should be green. The Joysticks light should also be green (see the Driver Station tips at the end of setup step 0).
6. In the VS Code terminal type this and press Enter:

```
py -m robotpy deploy
```

   Wait until it says the deploy succeeded. The terminal then shows what the robot prints. Press Ctrl+C to stop watching; the robot keeps running. The Driver Station console (the Messages area) shows the same lines.
   If it asks for a team number, type it. If it cannot find the robot, check the Wi-Fi connection and that the robot is on.

### B. Run it

Safety for every moving test:

- Clear about 3 meters around the robot. Move bags, chairs and cables.
- One person stands at the laptop with a hand ready for two keys: Enter disables the robot, and the space bar is the emergency stop (the robot stays stopped until it is restarted).
- Everyone else stands back from the robot, and nobody reaches toward a wheel while the robot is enabled.
- Disable first, then touch the robot.

1. Put the robot on the floor in an open space. Disable it if it is enabled.
2. In the Driver Station click Teleoperated, then Enable.
3. Test the driving. Gently push the left stick forward: the robot should drive away from you (forward). Pull it back: backward. Left stick left: it should slide left. Right stick left: it should turn counterclockwise (seen from above). Write what happened.
4. Verify the heading reset. Turn the robot by hand (disabled) about 90 degrees, enable, and push the left stick forward: the robot drives in its original forward direction (field-relative), not the way it now faces. Press Start (it runs resetHeading) and push forward again: it should now drive the way it faces. Write what you see.
5. Verify the lock. Hold the right bumper: the wheels form an X. Disable the robot first, then try to push the robot: it should not roll. Release the bumper and push again: it should roll more easily.
6. Test the auto. In the dashboard (Elastic, connected to the robot) find the Auto chooser and pick "Drive Forward". Put the robot at the start of that PathPlanner path: the path begins 2.0 m along and 4.0 m across on the field, but on the practice floor just put the robot on open floor with at least 1.5 m clear ahead. Enable in Autonomous: the robot drives about 1.2 m forward and stops. Measure it with a tape mark at the front bumper before you start.
7. Pick "Test S-Curve" and run it again: it drives a gentle S, and the console prints Hello from auto! at the end.

### Or try it in the simulator (no robot needed)

1. Open the project folder in VS Code and the terminal (Ctrl+backtick).
2. Run the copy command from step A.3 above.
3. Run this once (needs internet), then start the simulator:

```
py -m robotpy sync
py -m robotpy sim
```

4. In the simulator window click Autonomous under Robot State. The robot drives the chosen PathPlanner auto. Plug in a controller and drag it onto Joystick slot 0, then click Teleoperated to drive. The robot moves on the Field widget. Close the window to quit.

The simulator cannot do the tape-measure or look-at-the-wheel steps; those need the real robot.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Test | What I saw |
|---|---|
| Left stick forward: robot moved | |
| Left stick left: robot slid | |
| Right stick left: robot turned | |
| After turning by hand: stick forward drove (original direction or new direction) | |
| After pressing Start: stick forward drove | |
| Right bumper: wheels in an X, resists pushing? | |
| Drive Forward auto: distance driven (m) | |
| Test S-Curve: printed Hello from auto!? | |

## What you should see

The robot drives, slides and turns the way the sticks say. The right bumper locks it. Start makes the direction it currently faces become forward. Drive Forward moves it about 1.2 m, and Test S-Curve prints Hello from auto! at the end.

If it does not:

- The robot does not respond to the sticks: check the Driver Station shows the controller in slot 0 and its lights are green, and that you are in Teleoperated.
- A stick moves the robot the wrong way: the gyro or a module direction is wrong. Redo setup steps 3, 6 and 9.
- The auto does not run: the chooser may be empty. Check the PathPlanner files are in deploy/pathplanner (they deploy with the code).

## The code to look at

```python
class MyRobot(commands2.TimedCommandRobot):                         # our robot: runs 50 times a second
    def robotInit(self) -> None:                                    # runs ONCE, when the robot code starts
```

```python
self.drivetrain = Drivetrain()                              # make the drivetrain (uses robot_settings.py)
port = robot_settings.CONTROLLER_PORT                       # Driver Station USB slot (usually 0)
self.controller = CommandXboxController(port)               # the driver's Xbox controller
```

```python
self.drivetrain.driveWithController(self.controller)        # left stick drives, right stick turns
```

```python
lock = self.drivetrain.lockWheels()                         # a command: wheels in an X (hard to push)
self.controller.rightBumper().whileTrue(lock)               # runs while the right bumper is held
```

```python
def makeAuto(self):                                             # builds what autonomous will do
    return self.autos.selected()                                # the auto picked in the dashboard's "Auto" chooser
```

```python
def autonomousInit(self) -> None:                               # runs once when enabled in Autonomous
    self.autoCommand = self.makeAuto()                          # build the auto (makeAuto, above)
    if self.autoCommand is not None:                            # if there is an auto...
        scheduler = commands2.CommandScheduler.getInstance()    # the part that runs commands
        scheduler.schedule(self.autoCommand)                    # start the auto
```

- **MyRobot** is your robot. RobotPy creates it when the robot turns on.
- **robotInit** runs once, at power-on. This is where you build the robot: the drivetrain, the controller, the buttons.
- **Drivetrain()** is the whole swerve drive: 4 modules, the gyro, position tracking, and the autotune buttons. One line.
- **driveWithController** makes the sticks drive the robot whenever nothing else is using the drivetrain.
- **A button line** reads like a sentence: "right bumper, while held, lock the wheels".
- **makeAuto** builds the command for autonomous. Every example changes this function.
- **autonomousInit** runs when autonomous starts: it asks makeAuto for the command and schedules it (starts it running). **teleopInit** cancels it when the driver takes over.

## Key ideas

- **Commands** are things the robot does: drive, lock the wheels, print a message. Buttons and autos start commands.
- **The scheduler** runs every scheduled command 50 times a second until the command says it's finished.
- **Modes**: autonomous (the robot drives itself), teleoperated (the driver drives), test (used by autotune), disabled (nothing moves).
- **robot_settings.py** holds the wiring and measurements, so robot.py only describes behavior.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Find the line self.controller.rightBumper().whileTrue(lock). Change rightBumper to leftBumper, deploy, and try both bumpers. Then change whileTrue to onTrue and try again. Predict first: what changes each time?

<details>
<summary>Explain this in detail</summary>

Changing the button name moves the action to another button: now the left bumper locks the wheels and the right bumper does nothing. Each button on the controller has a method with a name like rightBumper, a, b, x, y, start or back.

whileTrue means the command runs while you hold the button and stops when you let go. onTrue means it starts when you press and runs until it finishes on its own. lockWheels never finishes on its own, so with onTrue the wheels would stay locked after you let go, until something else (like driving with the sticks) takes over the drivetrain. Choosing when a command runs is the main idea of button bindings.

</details>

### Exercise 2

Find hello = commands2.PrintCommand("Hello from auto!") and change the text to your team's name. Deploy, choose Test S-Curve, run Autonomous, and find your text in the console. At which moment is it printed, and why?

<details>
<summary>Explain this in detail</summary>

The message is printed after the robot finishes driving the S-curve. The PathPlanner auto "Test S-Curve" is a list: first the path, then a Named Command called printHello. addCommand("printHello", hello) is what connects the name in the PathPlanner app to the command in the code. When the auto reaches the step named printHello, it runs your command.

If the name typed in the app does not match the name in the code exactly, the step is skipped or the code reports an error. Names are matched as text, so spelling and capital letters matter.

</details>

### Exercise 3

Change self.controller.start().onTrue(reset) to self.controller.a().onTrue(reset). Deploy. Turn the robot by hand, press Start, then press A. What happens with each, and what does resetHeading do?

<details>
<summary>Explain this in detail</summary>

Now Start does nothing and A runs resetHeading. resetHeading tells the robot "the direction you are facing right now is forward", so pushing the stick forward after that drives the way the robot faces.

Field-relative driving needs a known forward. The gyro measures turning, but not which way is "toward the other end of the field". The driver decides that by lining up the robot and pressing the reset button. It is also why robot.py is restarted with the robot facing forward at the start.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

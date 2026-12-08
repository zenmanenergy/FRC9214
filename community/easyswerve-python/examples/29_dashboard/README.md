# 29: Show numbers on the dashboard

## What it does

Put the robot's position and heading on the dashboard, updated live.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- The practice carpet marked out, with its size typed into CARPET_LENGTH_M and CARPET_WIDTH_M in robot_settings.py (or CARPET_LENGTH_M = None on a big open floor).
- Elastic (WPILib's dashboard) connected to the robot or the simulator.
- An Xbox controller in slot 0.

Equipment:

- A tape measure
- Masking tape
- A protractor or the gap method

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\29_dashboard\robot.py robot.py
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

1. In Elastic, connect to the robot (or localhost for the simulator). Add widgets for the numbers: look in the SmartDashboard list for "My Robot/X (m)", "My Robot/Y (m)", "My Robot/Heading (deg)" and "My Robot/Enabled". Drag each onto a tab.
2. Put the robot on the floor, facing away from you. Mark the start with tape at the center of the front bumper. Restart the robot code: X, Y and Heading should read about 0.
3. Disabled, check Enabled shows false (and Heading is 0). Turn the robot by hand 90 degrees counterclockwise and watch Heading: it changes to about 90 (even while disabled, because the gyro works). Turn it back.
4. Enable in Teleoperated. Drive straight forward about 1 m with the stick. Stop. Read X and Y on the dashboard and measure with the tape from the start mark. Compare: X should match the distance ahead, Y near 0.
5. Slide left about 1 m: Y should increase to about 1.
6. Turn the robot 90 degrees counterclockwise with the right stick. Read Heading and check with the gap method.
7. Disable. The Enabled light turns off.
8. Drive around and come back to the start mark: X and Y should be near 0 again. How far off are they? That is the odometry drift.

### Or try it in the simulator (no robot needed)

1. Open the project folder in VS Code and the terminal (Ctrl+backtick).
2. Run the copy command from step A.3 above.
3. Run this once (needs internet), then start the simulator:

```
py -m robotpy sync
py -m robotpy sim
```

4. In the simulator, drive with a controller and watch the same widgets in Elastic. The robot moves on the Field widget. Close the window to quit.

The simulator cannot do the tape-measure or look-at-the-wheel steps; those need the real robot.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Test | Dashboard says | I measured |
|---|---|---|
| After driving 1 m forward: X | | |
| Y | | |
| After sliding 1 m left: Y | | |
| After turning 90 left: Heading | | |
| Back at the start mark after a round trip: X, Y | | |

## What you should see

X, Y and Heading follow the robot and agree with the tape measure within a few centimeters. Enabled is true only while enabled.

If it does not:

- X and Y are off by a constant factor: the wheel diameter is wrong (setup step 10).
- Heading counts the wrong way: the gyro direction (setup step 9).

## The code to look at

```python
def robotPeriodic(self) -> None:                                      # runs 50 times a second, in every mode
    pose = self.drivetrain.getPose()                                  # where the robot thinks it is (x, y, heading)
    board = wpilib.SmartDashboard                                     # a shorter name for the dashboard
    board.putNumber("My Robot/X (m)", pose.X())                       # show x (meters) on the dashboard
```

- **robotPeriodic** runs 50 times a second in every mode, even disabled.
- **getPose()** is where the robot thinks it is: X, Y (meters) and rotation.
- **putNumber(name, value)** sends a number to the dashboard. The slash in "My Robot/X (m)" groups values into a folder.

## Key ideas

- **Seeing inside the robot.** Dashboards are how teams check what the code thinks while the robot runs.
- **Periodic methods** (robotPeriodic, and autonomousPeriodic and teleopPeriodic if you add them) run every loop.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Add a new line in robotPeriodic after the others: board.putNumber("My Robot/Battery (V)", wpilib.RobotController.getBatteryVoltage()). Deploy and find the new number in Elastic. How does it change when you drive?

<details>
<summary>Explain this in detail</summary>

A new number appears. The battery voltage drops while the motors work hard (accelerating) and recovers when they stop. The putNumber function takes a name (it makes the widget) and a number. Anything you can compute you can display.

</details>

### Exercise 2

Change the name "My Robot/X (m)" to "My Robot/X (cm)" and change the value to pose.X() * 100. Predict what the dashboard shows after driving 1 m.

<details>
<summary>Explain this in detail</summary>

It shows about 100 on a widget named X (cm). Changing the name is not enough: you must also change the number to match the unit. A label with the wrong unit is a common bug. Always check that the name and the number agree.

</details>

### Exercise 3

Remove the line that shows Enabled and instead add: board.putString("My Robot/Mode", "Enabled" if enabled else "Disabled"). Predict what shows up in Elastic.

<details>
<summary>Explain this in detail</summary>

A text widget shows the word Enabled or Disabled. putBoolean makes a light and putString makes text. The if-else expression chooses which text to show based on the True or False value.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

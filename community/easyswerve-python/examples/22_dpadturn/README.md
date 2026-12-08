# 22: Point the robot with the D-pad

## What it does

Use the D-pad (the plus-shaped pad) to turn the robot to face up, left, down or right.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- An Xbox controller in slot 0.

Equipment:

- Masking tape
- A protractor or the gap method (setup step 9)

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\22_dpadturn\robot.py robot.py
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

1. Put the robot on the floor with 1 m clear around it. Restart the robot code with the robot facing away from you so that heading 0 is "away from the driver".
2. Lay a tape line on the floor along the robot's left side (80 cm long) to measure angles from.
3. Enable in Teleoperated. Press each D-pad direction and check the result:
   - Up: robot faces away from you (0 degrees).
   - Left: it turns to face left (90).
   - Down: it turns to face you (180).
   - Right: it turns to face right (-90).
4. For one turn (for example D-pad left), measure the angle error using the tape line and the gap method, or a protractor. Write it down.
5. While the robot turns, try to push the stick: does the robot turn first or drive? Write down what happens.
6. Press each direction three times and record the angle error each time.

### Or try it in the simulator (no robot needed)

1. Open the project folder in VS Code and the terminal (Ctrl+backtick).
2. Run the copy command from step A.3 above.
3. Run this once (needs internet), then start the simulator:

```
py -m robotpy sync
py -m robotpy sim
```

4. In the simulator, use a controller on Joystick slot 0. The robot moves on the Field widget. Close the window to quit.

The simulator cannot do the tape-measure or look-at-the-wheel steps; those need the real robot.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| D-pad direction | Expected heading | Measured (degrees) | Error |
|---|---|---|---|
| Up | 0 | | |
| Left | 90 | | |
| Down | 180 | | |
| Right | -90 | | |

## What you should see

Each direction turns the robot to the expected heading within about 2 degrees, the same every time.

If it does not:

- It turns the wrong way for left and right: swap the signs only if your gyro is verified (setup step 9). Otherwise check the gyro direction first.
- Nothing happens: the D-pad may be reported as a different slot; check the Driver Station USB tab.

## The code to look at

```python
turn = self.drivetrain.turnTo                               # a shorter name for turnTo
self.controller.povUp().onTrue(turn(0))                     # D-pad up: face away from the driver
self.controller.povLeft().onTrue(turn(90))                  # D-pad left: face left
```

- **povUp, povLeft, povDown, povRight** are the D-pad directions. They work like buttons.
- Up means "face away from the driver" (0 degrees), left 90, down 180, right -90.

## Key ideas

- **POV** stands for point of view. The D-pad reports an angle, and each direction is a button.
- **Matching the D-pad to field directions** makes it easy for the driver to aim the robot quickly.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change self.controller.povLeft().onTrue(turn(90)) to turn(45). Press D-pad left and measure the angle. Predict first.

<details>
<summary>Explain this in detail</summary>

The robot turns only half as far: 45 degrees to the left instead of 90. The number you give turnTo is the heading you want. Any angle works, not only the four main directions.

</details>

### Exercise 2

Add a new line after the others: self.controller.povUpRight().onTrue(turn(-45)). Deploy and press the D-pad diagonally up-right. What does the robot do?

<details>
<summary>Explain this in detail</summary>

The robot turns to face 45 degrees to the right (clockwise). The D-pad has eight directions: up, down, left, right, and four diagonals (povUpLeft, povUpRight, povDownLeft, povDownRight). Each one can have its own command.

</details>

### Exercise 3

Swap the signs: change povLeft to turn(-90) and povRight to turn(90). Predict what the driver will experience, then try it.

<details>
<summary>Explain this in detail</summary>

Pressing left now turns the robot to the right, and pressing right turns it to the left. It is confusing for a driver because the button no longer matches the direction. The code runs exactly as written: a bug here is a mismatch between what a human expects and the numbers. Positive angles are counterclockwise (left).

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

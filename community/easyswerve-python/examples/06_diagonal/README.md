# 06: Drive diagonally

## What it does

Combine forward and sideways to drive at an angle, while still facing straight ahead.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- The practice carpet marked out, with its size typed into CARPET_LENGTH_M and CARPET_WIDTH_M in robot_settings.py (or CARPET_LENGTH_M = None on a big open floor).

Equipment:

- A tape measure with millimeters
- Masking tape
- A phone stopwatch
- A pen and the table below

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\06_diagonal\robot.py robot.py
```

   This replaces your robot.py with this example's. Your robot_settings.py is not touched. To put the starting robot back later, run copy examples\01_basic\robot.py robot.py.
4. Turn the robot on and wait about one minute. Connect the laptop to the robot's Wi-Fi (its name starts with your team number), or plug a USB cable from the laptop into the roboRIO.
5. Open the Driver Station. The Communications light and the Robot Code light should be green.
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

1. Put the robot in the middle of the practice carpet, facing the long way. Restart the robot code (deploy again, or turn the robot off and on) so the robot's heading starts at 0 in this direction.
2. Put a thin strip of masking tape on the floor exactly under the center of the front bumper's front edge (the start mark). Put a second strip along the robot's left side, parallel to the robot, at least 60 cm long (the side line).
3. Predict the displacement: forward 0.2 x 1.5 x 2 = 0.6 m ahead and left 0.2 x 1.5 x 2 = 0.6 m left (a diagonal of about 0.85 m at 45 degrees). If the console says the move was shortened, the numbers are smaller. Write your prediction.
4. Enable in Autonomous. The robot drives forward and left at once for 2 seconds, without turning.
5. Disable. Measure the two parts separately: how far ahead of the start mark (forward), and how far left of the start mark (sideways). A set square or a second tape measure at right angles helps.
6. Check heading: measure the gap between the side line and the robot's side at the front and back; they should match.
7. Run it three times and record.

### Or try it in the simulator (no robot needed)

1. Open the project folder in VS Code and the terminal (Ctrl+backtick).
2. Run the copy command from step A.3 above.
3. Run this once (needs internet), then start the simulator:

```
py -m robotpy sync
py -m robotpy sim
```

4. In the simulator window click Autonomous under Robot State. The robot moves on the Field widget. Close the window to quit.

The simulator cannot do the tape-measure or look-at-the-wheel steps; those need the real robot.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Run | Forward (m) | Left (m) | Heading change (degrees) |
|---|---|---|---|
| 1 | | | |
| 2 | | | |
| 3 | | | |

## What you should see

The robot moves at 45 degrees with forward and left about equal, and the robot's heading does not change.

If it does not:

- Forward and left are very different: a wheel is not turning to the right angle (setup steps 4 and 5).
- It also rotates: heading hold may be off, or the wheels are mis-zeroed.

## The code to look at

```python
seconds = carpet.fitSeconds(2.0, forward=0.2, left=0.2)          # 2 s, or less to stay on the carpet
return self.drivetrain.driveFor(seconds, forward=0.2, left=0.2)  # forward AND left at once: diagonal
```

- **forward=0.2 and left=0.2 together** add up like arrows (vectors): equal parts forward and left point 45 degrees to the left.
- The robot keeps facing forward the whole time. Only the direction of travel is diagonal.

## Key ideas

- **Vectors.** Speed has a size and a direction. Forward and left are the two parts. The combined speed is sqrt(0.2 x 0.2 + 0.2 x 0.2) = 0.28.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change left=0.2 to left=-0.2 in both lines. Predict the direction first, then run it.

<details>
<summary>Explain this in detail</summary>

The robot drives diagonally forward and to the right. A negative left means right. With forward unchanged, only the sideways part reverses.

</details>

### Exercise 2

Change left=0.2 to left=0.1 (both lines). What angle does the path make with straight ahead? Work it out first, then measure forward and left distances and compute the angle again from them.

<details>
<summary>Explain this in detail</summary>

The path angle is the arctangent of left divided by forward = arctan(0.1 / 0.2) = about 26.6 degrees to the left of straight ahead. Measured forward is about 0.6 m and left about 0.3 m, and arctan(0.3 / 0.6) is the same 26.6 degrees.

Two speeds define a direction: forward and left are the two sides of a right triangle, and the robot goes along the diagonal.

</details>

### Exercise 3

Set forward=0.0 and left=0.2. Which example does it now match? What is different in the code between them?

<details>
<summary>Explain this in detail</summary>

It matches example 04 (strafe): a pure slide to the left. The only difference is that forward is 0. So example 04 is just a special case of example 06.

All the simple driving examples (02 to 07) use the same command, driveFor, with different combinations of forward, left and turn. One command, many motions.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

# 04: Drive sideways

## What it does

Slide sideways without turning. This is what makes swerve special: a normal (tank) drive robot can't do it.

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
copy examples\04_strafe\robot.py robot.py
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
2. Put a thin strip of masking tape on the floor exactly under the center of the front bumper's front edge (the start mark). Put a second strip along the robot's left side, parallel to the robot, at least 60 cm long (the side line). Also put a strip of tape on the floor along the robot's front bumper (the front line), at least 60 cm long, so you can measure sideways travel.
3. Predict: the robot slides to its left. left=0.25 for 2 seconds is 0.25 x 1.5 x 2 = 0.75 m (the carpet is narrower than it is long, so the console may say it was shortened). Write your prediction.
4. Enable in Autonomous. The robot slides left for 2 seconds, still facing forward, and stops.
5. Disable. Measure the sideways distance from the start mark to where the same point on the bumper ended up. Then check the heading: measure the gap between the front line and the bumper at the left end and at the right end. If it is still facing forward, the gaps are equal.
6. Run it three times and record each.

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

| Run | Predicted (m) | Measured left distance (m) | Gap at left end of bumper (cm) | Gap at right end (cm) |
|---|---|---|---|---|
| 1 | | | | |
| 2 | | | | |
| 3 | | | | |

## What you should see

The robot slides left without turning. The two bumper gaps match within about 1 cm. The distance is a little less than your prediction.

If it does not:

- The robot turns while sliding: the four wheels are not reaching their angles together. Redo setup steps 4 and 5.
- It slides right: the gyro or the wheel zeros are off; redo setup steps 4 and 9.

## The code to look at

```python
seconds = carpet.fitSeconds(2.0, left=0.25)                 # 2 s, or less to stay on the carpet
return self.drivetrain.driveFor(seconds, left=0.25)         # slide left for 2 s, still facing forward
```

- **left=0.25** slides left at quarter speed. Negative slides right.
- **forward and left are from the robot's point of view.** left means toward the robot's left side.

## Key ideas

- **Swerve modules steer.** All four wheels turn to point sideways, then drive. The robot doesn't have to face where it's going.
- **Three ways to move:** forward/back, left/right, and turning. A swerve robot can do all three at once.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change left=0.25 to left=-0.25 (in both lines). Predict the direction. Then run it and check.

<details>
<summary>Explain this in detail</summary>

The robot slides to its right. For left, a positive number is left and a negative number is right. The wheels all turn to point sideways and spin the other way. Swerve drive can move in any direction without turning the robot, which is the big advantage over a tank drive.

</details>

### Exercise 2

Change the move to forward=0.2 and left=0.2 (in both lines). Predict the direction of travel and its distance, then measure the forward and sideways parts.

<details>
<summary>Explain this in detail</summary>

The robot drives on a diagonal at 45 degrees, forward and left at once, covering about 0.6 m forward and 0.6 m left in 2 seconds (0.2 x 1.5 x 2 each), the diagonal distance is about 0.85 m. Forward and left are independent: the code adds the two velocities.

This is exactly what example 06 does. Seeing it appear from a small change is a good way to learn that the three numbers (forward, left, turn) combine.

</details>

### Exercise 3

Change 2.0 to 6.0 in the fitSeconds line. Run it. Why is the robot stopped earlier than 6 seconds? How could you check the number the code chose?

<details>
<summary>Explain this in detail</summary>

The carpet is narrower than it is long, so fitSeconds shortens the move so the robot stays on the carpet. The console prints a message when a move is shortened.

To see the number, add a line before the return: print(seconds). The value it prints is the time that actually fits. Printing a value is the simplest way to see what the code is thinking.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

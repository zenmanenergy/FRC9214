# 14: Drive an L

## What it does

Drive, turn a corner, drive again. Both moves use sensors, so the corner is a true 90 degrees.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- The practice carpet marked out, with its size typed into CARPET_LENGTH_M and CARPET_WIDTH_M in robot_settings.py (or CARPET_LENGTH_M = None on a big open floor).
- Setup steps 9 and 10 (gyro and wheel diameter) done.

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
copy examples\14_lshape\robot.py robot.py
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
2. Put a thin strip of masking tape on the floor exactly under the center of the front bumper's front edge (the start mark). Put a second strip along the robot's left side, parallel to the robot, at least 60 cm long (the side line). Add a line of tape across the floor where you expect the corner to be (first leg length ahead of the start mark).
3. Predict: it drives about 1.5 m (less if the carpet shortens it), turns left 90 degrees, and drives the second leg across. Draw the path on paper with your predicted lengths.
4. Enable in Autonomous.
5. Disable. Measure: the length of the first leg (start mark to the corner), the angle of the turn (gap method), and the length of the second leg (corner to the end).
6. Run it three times and record each result.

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

| Run | First leg (m) | Turn angle (degrees) | Second leg (m) |
|---|---|---|---|
| 1 | | | |
| 2 | | | |
| 3 | | | |

## What you should see

The robot draws a clean L: straight ahead, a quarter turn left, and straight across. Both legs are within about 2 cm of their targets.

If it does not:

- The second leg is not at 90 degrees to the first: check the gyro (setup step 9).
- The second leg is shorter than you asked: fitMeters shortened it (the carpet is narrow).

## The code to look at

```python
first = carpet.fitMeters(1.5)                               # 1.5 m, or less: the long way
second = carpet.fitMeters(1.5, carpet.SIDE_M)               # after the turn it goes across: less room
return commands2.SequentialCommandGroup(                    # these run one after another:
    self.drivetrain.driveDistance(first),                   # drive that far the way the robot faces
    self.drivetrain.turnTo(90),                             # then turn to face 90 degrees (left)
    self.drivetrain.driveDistance(second),                  # drive that far the way the robot faces
)
```

- After turnTo(90), the robot faces left. driveDistance drives in the direction the robot faces, so the second leg goes left on the field.

## Key ideas

- **Combining sensor moves.** driveDistance (12) plus turnTo (13) can drive any shape made of straight lines.
- **Compare with the square in 08.** There the robot slid without turning. Here it turns like a car. Both work on swerve; which is better depends on where the robot needs to face.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change turnTo(90) to turnTo(-90). Predict the new shape, then run it.

<details>
<summary>Explain this in detail</summary>

The L is mirrored: the robot drives ahead, turns right, and drives across to the right. A negative angle is clockwise.

</details>

### Exercise 2

Change the first leg: first = carpet.fitMeters(1.5) to first = carpet.fitMeters(0.8). Predict the shape, then run it.

<details>
<summary>Explain this in detail</summary>

The first leg is shorter (0.8 m), and the second leg is unchanged, so the L has legs of different sizes: 0.8 m and about 1.5 m or what the width allows. fitMeters picks the smaller of what you ask for and what fits.

</details>

### Exercise 3

Add two more commands at the end of the group: self.drivetrain.turnTo(180) and self.drivetrain.driveDistance(first). Predict the full path, then run it.

<details>
<summary>Explain this in detail</summary>

The robot turns to face backward (180 degrees) and drives the first distance again, which makes a U shape (three sides of a square) and ends level with the start, about 1.5 m to its left. Each command picks up where the last one left off, so chaining moves draws a path.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

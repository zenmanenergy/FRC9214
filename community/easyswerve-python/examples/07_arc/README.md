# 07: Drive in an arc

## What it does

Drive forward and turn at the same time to make a curve, like a car going around a corner.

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
- A string or second tape measure (to measure the curve)

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\07_arc\robot.py robot.py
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
2. Put a thin strip of masking tape on the floor exactly under the center of the front bumper's front edge (the start mark). Put a second strip along the robot's left side, parallel to the robot, at least 60 cm long (the side line). Tape a second mark where the back of the robot's left corner is.
3. Predict: forward 0.3 is 0.45 m/s. Turn 0.15 is 0.15 x 180 = 27 degrees per second. In 3 seconds it turns 81 degrees and drives 1.35 m along a curve. The radius of the curve is speed divided by turn rate in radians: 0.45 / (27 x 3.1416 / 180) = 0.95 m. Write down these predictions.
4. Enable in Autonomous. The robot drives a curve to the left for 3 seconds (less if the carpet is short).
5. Disable. Measure: how far ahead of the start mark it ended, how far left, and how far it turned (use the gap method from example 05 or a protractor).
6. Run it three times and record.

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

| Run | Forward (m) | Left (m) | Turned (degrees) |
|---|---|---|---|
| Predicted | 0.94 | 0.81 | 81 |
| 1 | | | |
| 2 | | | |
| 3 | | | |

## What you should see

The robot curves to the left and ends facing about 70 to 80 degrees left of where it started.

If it does not:

- It drives a straight line: turn is not being applied, or heading hold is fighting the turn. Check the code line has turn=0.15.
- It spins faster or slower than predicted: MAX_TURN_DEG_PER_S in robot_settings.py might not be 180.

## The code to look at

```python
seconds = carpet.fitSeconds(3.0, forward=0.3, turn=0.15)          # 3 s, or less to stay on the carpet
return self.drivetrain.driveFor(seconds, forward=0.3, turn=0.15)  # drive and turn at once: a curve
```

- **forward and turn together.** Because forward means "the way the robot faces" and the robot keeps turning, the path bends into a circle.

## Key ideas

- **Turning radius = speed / turning rate.** Here: speed 0.3 x 1.5 = 0.45 m/s, turning 0.15 x 180 = 27 degrees per second = 0.47 radians per second. Radius = 0.45 / 0.47 = about 0.96 m.
- **Compare with 06.** In 06 the robot kept facing forward, so it went in a straight line. Turning while driving forward is what makes the curve.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change turn=0.15 to turn=-0.15 (both lines). Predict what the path looks like. Then run it.

<details>
<summary>Explain this in detail</summary>

The robot curves to the right instead. A negative turn is clockwise, so the path bends right. Forward speed and curve radius stay the same, just mirrored.

</details>

### Exercise 2

Change turn=0.15 to turn=0.3 (both lines). Predict the radius and the total angle. Does the curve get tighter or wider? By how much?

<details>
<summary>Explain this in detail</summary>

The turn rate doubles to 54 degrees per second, so in 3 seconds it turns about 162 degrees, and the radius is halved (about 0.48 m). A higher turn rate with the same forward speed means a tighter circle. The radius of a curve is forward speed divided by turn rate.

</details>

### Exercise 3

Change forward=0.3 to forward=0.6 (both lines), keeping turn=0.15. Predict the radius. Does the robot turn the same angle?

<details>
<summary>Explain this in detail</summary>

The radius doubles (about 1.9 m), because it is going twice as fast for the same turn rate. The angle it turns in the same time stays about 81 degrees, since the turn rate did not change. If the carpet is short, the move is shortened and the angle will be smaller.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

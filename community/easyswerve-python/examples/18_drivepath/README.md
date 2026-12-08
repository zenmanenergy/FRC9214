# 18: Drive a path

## What it does

Drive one path from the PathPlanner app directly, without making an auto for it.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- The practice carpet marked out, with its size typed into CARPET_LENGTH_M and CARPET_WIDTH_M in robot_settings.py (or CARPET_LENGTH_M = None on a big open floor).
- Setup steps 9, 10 and 11 done (gyro, wheel size and the position PID), because PathPlanner depends on all three. The PathPlanner app is optional for just running the examples; Day 3 of the root README.md explains how to install it.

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
copy examples\18_drivepath\robot.py robot.py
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

1. Put the robot at one end of the practice carpet, facing the long way, centered side to side, with the back bumper about 20 cm from the edge (measure the 20 cm). The PathPlanner autos here are 1.2 m long and reset the robot's position to the start of the path, so where you place the robot is where the path starts. Restart the robot code first so the heading is 0.
2. Put a thin strip of masking tape on the floor at the center of the front bumper's front edge (the start mark), and a strip along the robot's left side (the side line), at least 80 cm long.
3. The path "S-Curve" goes from the start toward a point 1.2 m ahead with a slight bend (a gentle S, a few centimeters to about 10 cm of sideways wiggle). Predict: the robot ends about 1.2 m ahead of the start mark, almost on the same line.
4. Enable in Autonomous.
5. Disable. Measure forward distance and the sideways offset of the end point from the line through the start (use the side line as a reference).
6. Run three times and record.
7. Optional: in the PathPlanner app, open the S-Curve path, drag the middle control point sideways by a small amount, save, deploy, and run again. Measure the new sideways offset.

### Or try it in the simulator (no robot needed)

1. Open the project folder in VS Code and the terminal (Ctrl+backtick).
2. Run the copy command from step A.3 above.
3. Run this once (needs internet), then start the simulator:

```
py -m robotpy sync
py -m robotpy sim
```

4. In the simulator window click Autonomous under Robot State. The Field widget shows the path the robot follows. The robot moves on the Field widget. Close the window to quit.

The simulator cannot do the tape-measure or look-at-the-wheel steps; those need the real robot.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Run | Forward (m) | Sideways offset at the end (cm) | Heading at the end (degrees) |
|---|---|---|---|
| 1 | | | |
| 2 | | | |
| 3 | | | |

## What you should see

The robot follows the gentle S and ends about 1.2 m ahead, facing the same way it started, within a few centimeters.

If it does not:

- It ends somewhere else each run: the starting position was not the same each time. Use the tape marks.
- It curves much more or less than the path: check WHEEL_DIAMETER_M and the position tuning (setup steps 10 and 11).

## The code to look at

```python
return self.autos.drivePath("S-Curve")                      # drive the path called S-Curve (PathPlanner app)
```

- **drivePath("S-Curve")** sets the robot's position to the start of the S-Curve path, then follows it.

## Key ideas

- **Following a path** means the robot constantly compares where it is with where the path says it should be, and corrects. It's the same measure-compare-act idea as driveDistance in 12, in two dimensions plus rotation.
- **Position reset.** The robot can only follow a path drawn on the field if it knows where it is on the field. drivePath tells it: you're at the start.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change "S-Curve" to "Drive Forward" in drivePath. Predict how the path differs, then run it.

<details>
<summary>Explain this in detail</summary>

The robot drives straight instead of in an S. drivePath takes the name of a path file (in deploy/pathplanner/paths, without .path). It does two things: it sets the robot's position to the start of the path, then follows the path. So the path file decides the shape, and the code just names it.

</details>

### Exercise 2

Try "Drive Forward 2m" as the path name. Make sure you have 2.5 m of clear floor ahead, and a carpet long enough (CARPET_LENGTH_M). Predict the distance, then run it.

<details>
<summary>Explain this in detail</summary>

The robot drives about 2 m instead of 1.2 m. It is another saved path. If your carpet is shorter than the path, the robot would drive off the carpet: the carpet limits in robot_settings.py do not shorten PathPlanner paths, only the simple driveFor and driveDistance examples. So you must check that the path fits.

</details>

### Exercise 3

Wrap the path in a timeout: replace the return line with return self.autos.drivePath("S-Curve").withTimeout(1.0). Predict, then run it.

<details>
<summary>Explain this in detail</summary>

The robot starts the S-curve and stops partway after 1 second, because the timeout ends the command before the path finishes. withTimeout works on any command. It is a good way to put a safety limit on an auto.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

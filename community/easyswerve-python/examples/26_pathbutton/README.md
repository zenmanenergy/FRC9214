# 26: Drive a path from a button

## What it does

Hold A: the robot drives itself to the start of a path, then follows it exactly. Good for lining up the same way every time.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- A big clear floor, about 6 m by 5 m (or a real field).
- An Xbox controller in slot 0.
- Setup steps 9, 10 and 11 done.

Equipment:

- A long tape measure (5 m or more)
- Masking tape

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\26_pathbutton\robot.py robot.py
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

1. Understand the numbers: the robot starts every program run thinking it is at x = 0, y = 0, facing 0. The path "Drive Forward" begins at x = 2.0 m, y = 4.0 m on the field map and goes 1.2 m ahead (to x = 3.2 m). The command goToPath first drives the robot to the start of the path (2 m ahead and 4 m left of where it began), and then follows the path (1.2 m further ahead).
2. Restart the code with the robot at your start mark. Mark the path start (2.0 m ahead, 4.0 m left) and the path end (3.2 m ahead, 4.0 m left) with tape.
3. Clear the floor. Someone has a hand on Enter.
4. Enable in Teleoperated and hold A. The robot drives to the path start, and then along the path. Let go of A to stop.
5. When it finishes, measure from the end mark to the center of the robot.
6. Repeat three times, restarting the code each time.

### Or try it in the simulator (no robot needed)

1. Open the project folder in VS Code and the terminal (Ctrl+backtick).
2. Run the copy command from step A.3 above.
3. Run this once (needs internet), then start the simulator:

```
py -m robotpy sync
py -m robotpy sim
```

4. In the simulator, click Teleoperated, drag a controller to slot 0, and hold A. The robot moves on the Field widget. Close the window to quit.

The simulator cannot do the tape-measure or look-at-the-wheel steps; those need the real robot.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Run | Reached the path start mark? (error, cm) | Final position error from the end mark (cm) |
|---|---|---|
| 1 | | |
| 2 | | |
| 3 | | |

## What you should see

The robot drives itself to the start of the path and then along it to the end, within about 10 cm of the end mark.

If it does not:

- It stops at the path start and does not continue: you let go of A, or the path could not be followed. Read the console.
- It misses the marks: the start position was not where you restarted the code.

## The code to look at

```python
goPath = self.autos.goToPath("Drive Forward")               # get to the path's start, then drive it
self.controller.a().whileTrue(goPath)                       # hold A to run it; let go to stop
```

- **goToPath** combines 25 and 18: pathfind to the path's start, then follow the path.

## Key ideas

- **Why not just driveTo the end?** The path controls the last part of the approach: the angle and speed the robot comes in at. That's what makes lining up repeatable, for example to score.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change the path name to "S-Curve". Predict how the final part differs, then run it.

<details>
<summary>Explain this in detail</summary>

After pathfinding to the start, the robot follows the gentle S-curve instead of the straight line. Both paths start at the same point (2.0, 4.0) so the approach is the same. The path decides the shape of the last part.

</details>

### Exercise 2

Change goToPath("Drive Forward") to goToPath("Drive Forward", 1.0). Predict the difference, then time the approach.

<details>
<summary>Explain this in detail</summary>

The second number is the top speed in meters per second for the approach (1.0 m/s). The default is 3.0, but the robot is also limited by MAX_SPEED_MPS (1.5), so the approach is slower by one-third. Reducing it is a good idea when you test in a small space.

</details>

### Exercise 3

Change whileTrue(goPath) to onTrue(goPath). Press A once and let go. What happens, and what could go wrong in a match?

<details>
<summary>Explain this in detail</summary>

The robot keeps driving after you let go, until it finishes the path. With whileTrue, letting go is the way to stop it. With onTrue the driver cannot cancel it by letting go, which can be unsafe. Choose the one that fits the job.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

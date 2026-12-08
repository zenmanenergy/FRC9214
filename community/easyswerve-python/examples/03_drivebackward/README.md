# 03: Drive backward

## What it does

The same as 02, but backward. A negative speed means the other direction.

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
copy examples\03_drivebackward\robot.py robot.py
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
3. Predict: the robot should drive backward the same distance as example 02 drives forward (0.25 x 1.5 x 2 = 0.75 m, minus a little). Write down your prediction.
4. Enable in Autonomous. The robot drives backward for 2 seconds and stops.
5. Disable. Measure from the start mark to where the same point on the front bumper's edge ended up. Measure to the millimeter. Then measure sideways drift from the side line at the front and the back.
6. Run it three times and record each result.
7. Compare with a run of example 02 if you have one: backward and forward should be about the same distance.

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

| Run | Predicted (m) | Measured backward distance (m) | Sideways drift (cm) |
|---|---|---|---|
| 1 | | | |
| 2 | | | |
| 3 | | | |

## What you should see

The robot drives straight backward about the same distance as it drives forward in example 02. A negative forward value means backward.

If it does not:

- It drives forward: you are running the wrong robot.py. Check the copy command and deploy again.
- It curves: see example 02.

## The code to look at

```python
seconds = carpet.fitSeconds(2.0, forward=-0.25)             # 2 s, or less to stay on the carpet
return self.drivetrain.driveFor(seconds, forward=-0.25)     # negative forward = backward, 2 seconds
```

- **forward=-0.25**: the minus sign reverses the direction. There's no separate "backward" command.

## Key ideas

- **Signs carry direction.** Positive forward, negative backward. The same idea comes back for left/right and for turning.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change forward=-0.25 to forward=0.25 in both lines. Deploy and run. What happens? What does the minus sign mean?

<details>
<summary>Explain this in detail</summary>

The robot drives forward, the same as example 02. The sign of forward gives the direction: positive is toward the front of the robot, negative is toward the back. The size of the number is the speed.

The same pattern applies to left (positive is left, negative is right) and turn (positive is counterclockwise, negative is clockwise). One number carries both the speed and the direction.

</details>

### Exercise 2

Change the speed to forward=-0.5 in both lines. Predict the distance, then measure it. Does the measured distance double?

<details>
<summary>Explain this in detail</summary>

It is close to double, but not exactly, for the same reason as in example 02: the robot takes time to speed up, which is a bigger share of a short, slow move. At 0.5 the robot spends proportionally more of the 2 seconds at full commanded speed, so the measured distance often comes out slightly more than double.

If the carpet is short, the console reports a shortened move and the distance is limited by the carpet.

</details>

### Exercise 3

Change 2.0 in fitSeconds to 10.0 (leave the driveFor line using the result). Predict what happens on your carpet and run it, with someone ready on the Disable key.

<details>
<summary>Explain this in detail</summary>

carpet.fitSeconds(10.0, forward=-0.25) would be 10 seconds, but it shortens the time so the robot does not leave the carpet, and the console says so. The robot stops near the edge instead of driving off. If CARPET_LENGTH_M = None (a big floor), it would drive the full 10 seconds, about 3.75 m.

fitSeconds is a safety helper: you ask for a time, and it gives back the time that fits the room. It works from the carpet size and the robot size in robot_settings.py.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

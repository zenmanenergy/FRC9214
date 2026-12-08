# 12: Drive a distance

## What it does

Drive exactly 2 meters (or less, to fit the practice carpet), measured with the wheel encoders, instead of driving for a time.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- The practice carpet marked out, with its size typed into CARPET_LENGTH_M and CARPET_WIDTH_M in robot_settings.py (or CARPET_LENGTH_M = None on a big open floor).
- Setup step 10 (wheel diameter) done, so the encoders measure distance correctly. If you skipped it, this example will still run but its distances will be off by the wheel-size error.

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
copy examples\12_drivedistance\robot.py robot.py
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
3. Predict: the robot drives 2 m (or less if the carpet is short) and stops within about 1 cm. Write down the distance the console says it will drive, or the number you expect.
4. Enable in Autonomous with the stopwatch. Time how long it takes from start to stop.
5. Disable. Measure the distance from the start mark to the front bumper to the millimeter. Compare with the target.
6. Run it three times. This is much more repeatable than the time-based moves in example 02.
7. Compare with example 02: set the same carpet and see which one repeats better.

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

| Run | Target (m) | Measured (m) | Error (cm) | Time to finish (s) |
|---|---|---|---|---|
| 1 | | | | |
| 2 | | | | |
| 3 | | | | |

## What you should see

The robot stops within about 1 to 2 cm of the target, and the three runs agree to within a centimeter or so.

If it does not:

- It is consistently short or long by the same percentage: the wheel diameter is wrong (setup step 10).
- It overshoots and rocks back: the position PID may not be tuned (setup step 11).

## The code to look at

```python
meters = carpet.fitMeters(2.0)                              # 2 m, or less to stay on the carpet
return self.drivetrain.driveDistance(meters, speed=0.3)     # drive exactly that far (wheel encoders), speed 0.3
```

- **carpet.fitMeters(2.0)** is 2 m, or less if the practice carpet is too short (easyswerve/carpet.py works out the room from CARPET_LENGTH_M and CARPET_WIDTH_M in robot_settings.py). On a big floor, set CARPET_LENGTH_M = None and it is always 2 m.
- **driveDistance(meters)** keeps driving until the robot's position says it has gone that far, slowing down as it gets close.
- **speed=0.3** is the top speed on the way. It changes how fast it gets there, not how far it goes.

## Key ideas

- **Sensors vs. timing.** driveFor (02) guesses distance from time. driveDistance measures it. Measuring is more accurate, especially if the battery is low or the robot is heavy.
- **Feedback.** The robot checks a sensor every loop and decides whether to keep going. This idea (measure, compare, act) is at the heart of robot control.
- **Two loops.** Inside each SPARK MAX, a speed PID makes each wheel go the speed it's asked for. driveDistance adds a position PID around it: every loop it compares where the robot is with the target spot and asks for a speed. Far away: fast (up to the speed you gave). Close: slower and slower, so it arrives gently instead of braking hard at the line and rolling past. If it does roll past, the PID drives it back.
- **Why not just stop at 2 m?** A speed PID only knows speed, not where to stop. If you ask for full speed until the line and then 0, the robot needs some distance to brake, and that distance grows with speed.
- **The gains are tuned, not guessed.** The position PID's P, I and D come from setup step 11 (00_11_autotuneposition), which measures your robot and tries two sets of gains on real moves. It also holds the heading, so the robot doesn't turn on the way.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change speed=0.3 to speed=0.6, then to 0.15. Predict whether the distance changes, and how the time to finish changes. Run each and measure both.

<details>
<summary>Explain this in detail</summary>

The distance stays the same (2 m), because the target is a distance, not a time. The time changes: faster speed finishes sooner. The speed is only the top speed on the way. Near the target the code slows down so it stops gently. Compare with example 02, where changing the speed changed the distance.

</details>

### Exercise 2

Change driveDistance(meters, speed=0.3) to driveDistance(-1.0). Predict the direction and distance. Make sure there is 1 m of clear floor behind the robot. Run it and measure.

<details>
<summary>Explain this in detail</summary>

The robot drives 1 m backward, and stops. A negative distance means backward. (The fitMeters line is unused when you replace the return line, so check the space yourself.)

</details>

### Exercise 3

Change carpet.fitMeters(2.0) to carpet.fitMeters(0.5). Run it three times and measure the error each time. Is the error in centimeters about the same as for 2 m?

<details>
<summary>Explain this in detail</summary>

The error is usually about the same in centimeters, or a bit smaller. The robot measures its position, so it does not matter how far it goes: the stopping accuracy is set by how well it slows down at the end. That is the opposite of time-based moves, where the error grows with the distance.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

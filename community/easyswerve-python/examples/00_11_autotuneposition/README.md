# Setup step 11: Tune driving to a spot (position and heading PID)

## What it does

Tunes the PID that drives the robot to a spot and turns it to face a direction. driveDistance, turnTo, heading hold, driveTo and the PathPlanner autos all use it: every loop they compare where the robot IS with where it SHOULD be and ask for the speed that closes the gap. Instead of guessing P, I and D, this step finds them two ways, tries both on real moves, and keeps the set that stops closest to the target.

## Before you start

You need:

- Setup steps 0 to 10 done. This step relies on a tuned steering (step 7), a tuned drive (step 8), a working gyro (step 9) and a correct WHEEL_DIAMETER_M (step 10).
- A practice carpet or clear floor with CARPET_LENGTH_M and CARPET_WIDTH_M in robot_settings.py (or None on a big floor).
- A charged battery.

Equipment:

- A tape measure with millimeters
- Masking tape
- A pen and the table below

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\00_11_autotuneposition\robot.py robot.py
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

Part 1: Tune.

1. Put the robot at one end of the carpet, facing the long way, centered side to side, with the back bumper about 20 cm from the edge. The 20 cm lets it turn on the spot without the wheels going off the carpet. Put tape marks at the back bumper and at the left side of the robot so you can put it back in the same place.
2. Someone stands at the laptop with a hand on Enter (disable); space bar is the emergency stop.
3. In the Driver Station click Test, then Enable. It takes about a minute and a half: the robot turns on the spot, drives a little forward and back, rocks back and forth, then does check moves. If you disable, nothing is saved.
4. Read the console. For heading and for position it reports two sets of gains (from the model and from Ziegler-Nichols), tries both on real moves, and keeps the better one. Write down which one won for each.
5. The results are saved automatically. Restart the robot code (or deploy again) so driveTo and the PathPlanner autos use them.

Part 2: Check how accurate it is.

1. Put the robot back at the start marks. Now enable in Autonomous. The robot drives 1 m forward, turns 90 degrees left and back, then drives 1 m back. The console prints how far off it stopped each time.
2. Measure with the tape: put a tape mark at the front bumper's edge at the start. After the first 1 m drive, disable (or stop the auto early: let the run continue only if you can safely measure), measure from the mark to the bumper edge in millimeters. Compare with the console's number.
3. After the turn move, check the heading: with a tape line along the robot's side (as in setup step 9), measure the gap at front and back to get the angle error.
4. Repeat the whole Autonomous run three times. The robot should stop within 2 cm and 1.5 degrees each time (the pass limits).
5. If the result is worse than 2 cm, redo setup step 10 (wheel diameter).

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Gains | Heading | Position |
|---|---|---|
| Which won (model or Ziegler-Nichols) | | |
| P / I / D | | |

| Run | Forward 1 m: console says off by (cm) | I measured (cm) | Heading error after turns: console (deg) | I measured (deg) |
|---|---|---|---|---|
| 1 | | | | |
| 2 | | | | |
| 3 | | | | |

## What you should see

Each move stops within about 2 cm and 1.5 degrees of the target, three runs in a row, and what you measure with the tape matches what the console says (within about 1 cm).

If it does not:

- The tape says you are 2 cm or more off while the console says you are close: the wheel diameter is wrong (setup step 10) or the wheels slip.
- The robot overshoots and rocks: the gains are too aggressive. Run the tuning again with a charged battery, or tune on the floor surface you will use.
- Nothing happens when you enable: you are not in Test mode for the tuning, or not in Autonomous for the check.

## The code to look at

```python
tuner = self.drivetrain.autotuner                                      # the autotuner (part of the drivetrain)
self.tuneCommand = tuner.positionCommand()                             # the position tuning command
```

```python
d.driveDistance(meters),                                           # 1. forward
self.check("forward", meters, 0.0),
d.turnTo(90),                                                      # 2. face left
```

- **autotuner.positionCommand()** is the same as the dashboard's "Autotune/3 Position" button. It tunes the heading first (turning on the spot), then the position (driving forward and back).
- **makeAuto** drives 1 m, turns 90 degrees and back, and drives back, so you can see how accurate the new gains are. check() prints how far from each target the robot stopped.
- **resetOdometry(Pose2d())** says "the robot is at x = 0, y = 0 now", and zeroHeading() says "the robot faces 0 degrees now", so the targets are easy numbers.

## Key ideas

- **Way 1, the model.** The robot is asked for a sudden speed (0.6 m/s, or a spin) and the code records how it follows: a short dead time before it starts to move, then a lag while it gets up to speed. The SIMC rules (by Sigurd Skogestad) turn those two times into P, I and D.
- **Way 2, Ziegler-Nichols.** The same method as setup step 7, on the whole robot: only P, small steps, P raised each time until the robot rocks back and forth by the same amount every swing. That gives Ku and Tu, and the "no overshoot" row gives P, I and D.
- **The real test decides.** Each set does real moves: 1 m out and back, and 90 degrees and back. The one that stops closest to the target is kept (if both stop about as close, the one that rolls past less). It must stop within 2 cm and 1.5 degrees to pass.
- **Why tune on the floor?** Position control is the whole robot moving: its weight, the carpet, the wheels' grip. On blocks none of that is there.
- **I only works close to the target.** I adds a push when the robot sits a little off for a while, but only within 3 cm (3 degrees). Farther away, P does the work, so I doesn't build up during a long drive and push the robot past the target.
- **driveTo and the autos need a restart.** PathPlanner reads the gains once, when the robot code starts. driveDistance, turnTo and heading hold use the new gains right away.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

In the check auto, find the first drive: d.driveDistance(meters). Change the distance to 0.3 m. Predict: will the robot stop as accurately as with 1 m? Run it three times and measure the error each time.

<details>
<summary>Explain this in detail</summary>

Short moves are harder. The robot barely reaches its speed before it must slow down, and any starting delay or settling error is a larger part of the whole move. You may see a larger error in centimeters, and more variation between runs.

This is why you tune on moves of realistic size: gains that are good for 1 m may not be perfect for 0.3 m.

</details>

### Exercise 2

Change the turn in the check auto from turnTo(90) to turnTo(45). Run it and measure the heading error with the tape and gap method. Is a smaller turn easier or harder to get exactly right?

<details>
<summary>Explain this in detail</summary>

A smaller turn is usually easier in absolute terms (there is less distance to cover and less to overshoot), but the angle you must measure is also smaller, so your measurement error matters more. If your tape measure reading is off by 1 mm over a 70 cm baseline, that is about 0.08 degrees, small compared with 1.5 degrees.

The code's pass limit is 1.5 degrees whatever the turn size, so a 45 degree turn must be about as accurate as a 90 degree one.

</details>

### Exercise 3

After the position tuning, change WHEEL_DIAMETER_M in robot_settings.py to 0.095 (a deliberately wrong value, 6 mm too small), deploy, and run the Autonomous check. Predict the error of the 1 m drive, then measure it. Put the real value back afterward.

<details>
<summary>Explain this in detail</summary>

With a diameter that is too small, the robot believes each wheel turn rolls less distance than it really does, so it keeps driving until its encoders say 1 m, which is actually farther. The real distance is about 1.0 x 0.1016 / 0.095 = 1.07 m, about 7 cm too far, and the console would say it is accurate.

This is the lesson of this whole chain: the tuning makes the robot hit the number the sensors report. Only a tape measure can tell you whether the sensors are right. That is why setup step 10 comes before this step.

</details>

Next: [01_basic](../01_basic/README.md)

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

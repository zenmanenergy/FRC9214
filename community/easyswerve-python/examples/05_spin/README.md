# 05: Spin in place

## What it does

Turn in a circle without moving: 3 seconds of spinning counterclockwise.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).

Equipment:

- A tape measure with millimeters
- Masking tape
- A phone stopwatch
- A pen and the table below
- A protractor or the gap method below

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\05_spin\robot.py robot.py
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

1. Put the robot on open floor with at least 1 m clear on every side. Restart the robot code so heading starts at 0.
2. Lay a strip of tape on the floor along the robot's left side (the side line), at least 80 cm long, and mark the front of the robot with a short strip of tape on the floor in front of the bumper. This is your reference direction.
3. Predict the angle: turn x MAX_TURN_DEG_PER_S x seconds. With turn=0.3, MAX_TURN_DEG_PER_S = 180 and 3 seconds, that is 0.3 x 180 x 3 = 162 degrees. Write it down.
4. Enable in Autonomous. The robot spins in place for 3 seconds (positive turn is counterclockwise seen from above).
5. Disable. Measure the angle it turned. Easy way: line the side line up with where the robot's side is now. Or use the gap method: measure the gap between the tape and the robot's side at the front and back, divide the difference by the distance between the two spots, and multiply by 57.3 to get degrees (this works for small errors only, so for a large angle use a protractor placed on the floor against the tape).
6. Which way did it turn? Counterclockwise is positive.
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

| Run | Predicted angle (degrees) | Measured angle (degrees) | Direction (CCW or CW) |
|---|---|---|---|
| 1 | | | |
| 2 | | | |
| 3 | | | |

## What you should see

The robot spins counterclockwise in place without drifting away much. It turns roughly 150 to 160 degrees, a little less than the prediction.

If it does not:

- It drifts across the floor while turning: the four wheels are not at exactly the right angles for spinning (check setup steps 4 and 5).
- It turns clockwise: a positive turn should be counterclockwise. The gyro or the wheel directions are flipped.

## The code to look at

```python
return self.drivetrain.driveFor(3.0, turn=0.3)              # spin in place for 3 s (+ = counterclockwise)
```

- **turn=0.3** spins at 30 % of the top turning speed. Positive is counterclockwise (seen from above), negative is clockwise.
- Top turning speed is MAX_TURN_DEG_PER_S in robot_settings.py: 180 degrees per second to start. So 0.3 is 54 degrees per second.

## Key ideas

- **Counterclockwise is positive.** This is the math convention (like angles on the unit circle) and WPILib uses it everywhere.
- **The wheels point in a circle** around the robot's center so the robot spins in place.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change turn=0.3 to turn=-0.3. Predict the direction, then run it. Does it come back to where example 05 ended?

<details>
<summary>Explain this in detail</summary>

It spins clockwise by about the same angle. A negative turn is clockwise. Run the positive spin and then the negative spin on the same spot and the robot ends up almost where it started, because the two cancel out.

</details>

### Exercise 2

Change 3.0 to 6.0 (seconds). Predict the angle using the formula, then measure it. Is it twice as far? How can you see how many full turns it made?

<details>
<summary>Explain this in detail</summary>

The prediction is 0.3 x 180 x 6 = 324 degrees, almost a full turn. The measured angle is usually a bit less because of the start-up. To count turns, watch it: after one full turn the front of the robot is back at the tape.

If the robot turned more than 360 degrees you would not be able to tell from the final position alone (370 degrees looks the same as 10). The gyro in the code handles that, but a person measuring with a protractor has to watch the whole move.

</details>

### Exercise 3

Open robot_settings.py and change MAX_TURN_DEG_PER_S = 180 to 90. Deploy and run example 05 without changing robot.py. Predict, then measure. Put it back to 180 afterward.

<details>
<summary>Explain this in detail</summary>

The robot turns about half as far (about 81 degrees), because turn=0.3 means 30 percent of the maximum turn rate, and the maximum is now half as large. The same trick as MAX_SPEED_MPS: fractions in the code, and a limit in robot_settings.py that sets what 1.0 means.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

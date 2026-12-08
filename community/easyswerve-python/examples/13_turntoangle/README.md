# 13: Turn to an angle

## What it does

Turn until the robot faces 90 degrees (a quarter turn left), using the gyro.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- Setup step 9 (gyro check) done, so the gyro heading is trustworthy.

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
copy examples\13_turntoangle\robot.py robot.py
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

1. Put the robot on open floor with at least 1 m clear around. Turn it on and wait for the gyro to finish calibrating (about 20 seconds, keep it still). Then deploy or restart the code so that heading is 0 in the direction the robot faces now: 0 is the direction the robot faced when the code started (or when Start was last pressed in example 01).
2. Lay a strip of tape on the floor along the robot's left side and at least 80 cm long (the start line). Measure the gap between the tape and the robot's side at the front and back and write them down.
3. Predict: turnTo(90) turns the robot to face 90 degrees counterclockwise from its starting direction, which is a quarter turn to the left.
4. Enable in Autonomous. The robot turns left and stops.
5. Disable. Measure the angle it turned: the new gap at front and back, using the gap method (difference of gaps divided by the distance between them, times 57.3), or a protractor against the tape. It should be 90 degrees.
6. Run it three times, putting the robot back on the tape each time. Restart the code each time so heading is 0 again.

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

| Run | Target (degrees) | Measured angle (degrees) | Error (degrees) |
|---|---|---|---|
| 1 | 90 | | |
| 2 | 90 | | |
| 3 | 90 | | |

## What you should see

The robot turns a quarter turn to the left and stops within about 2 degrees of 90.

If it does not:

- It turns about 90 degrees the wrong way: the gyro direction is wrong (setup step 9).
- It ends at the wrong angle every time: if you did not restart the code, heading was not 0 at the start. The target is absolute, not relative.

## The code to look at

```python
return self.drivetrain.turnTo(90)                           # turn to face 90 degrees (left), using the gyro
```

- **turnTo(90)** turns until the gyro says the robot faces 90 degrees, then stops.
- **Angles are absolute, not "turn by".** 0 is the direction the robot faced at the start (or after resetHeading). 90 is left, -90 is right, 180 is backward.

## Key ideas

- **The gyro (navX)** measures which way the robot faces.
- **PID control.** Inside turnTo, the turning speed comes from the error (how far from the target): P turns faster the farther off it is, I adds a push if it sits a little off for a while, D calms it down as it gets close. Far away: turn fast. Close: turn slowly, so it doesn't overshoot. The P, I and D are tuned by setup step 11.
- **Done means close and still.** turnTo finishes when it has stayed within 1 degree, and stopped turning, for a tenth of a second.
- **The same idea keeps the robot straight.** Heading hold (example 36) uses the same heading PID: while the robot drives without turning, it turns back a little whenever it has drifted off.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change turnTo(90) to turnTo(-90). Predict, then run it (restart the code first so heading is 0).

<details>
<summary>Explain this in detail</summary>

The robot turns a quarter turn to the right (clockwise). The angle given to turnTo is an absolute heading: 0 is the way the robot faced at startup, positive is counterclockwise and negative is clockwise.

</details>

### Exercise 2

Without restarting the code, run the auto twice in a row, turnTo(90) each time. What does the robot do on the second run? Why?

<details>
<summary>Explain this in detail</summary>

On the second run it does not turn at all, because it is already facing 90. turnTo means "face this direction", not "turn this much". The code compares where the robot faces now with the target. That is why the same command is also safe to run twice.

</details>

### Exercise 3

Change turnTo(90) to turnTo(180). Predict how far it turns and which way, then run it. Then try turnTo(-170) starting from 170 (turn first with turnTo(170)). Which way does it go?

<details>
<summary>Explain this in detail</summary>

turnTo(180) turns the robot all the way around. From 170 to -170 the shortest way is only 20 degrees (through 180), not 340. The code takes the shortest route around the circle, so angles that wrap are handled correctly.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

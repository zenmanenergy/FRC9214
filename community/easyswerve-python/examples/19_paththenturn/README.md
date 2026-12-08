# 19: Drive a path, then turn around

## What it does

Mix a PathPlanner path with a simple move in one sequence.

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
- A protractor or the gap method (setup step 9) for the angle

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\19_paththenturn\robot.py robot.py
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
3. Predict: the robot drives the 1.2 m path forward, then turns on the spot to face 180 degrees (backward, the way it came).
4. Enable in Autonomous.
5. Disable. Measure: forward distance from the start mark, and the final angle (the robot should face the opposite direction, 180 degrees from where it began; use the side line: it should be parallel to the robot's side).
6. Run three times and record.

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

| Run | Forward (m) | Final heading (degrees) | Heading error from 180 (degrees) |
|---|---|---|---|
| 1 | | | |
| 2 | | | |
| 3 | | | |

## What you should see

The robot drives the path and then turns around on the spot to face the way it came, within about 2 degrees.

If it does not:

- It turns the wrong amount: the starting heading was not 0. Restart the code with the robot facing the long way.
- It does not turn: check the gyro (setup step 9).

## The code to look at

```python
return commands2.SequentialCommandGroup(                    # these run one after another:
    self.autos.drivePath("Drive Forward"),                  # 1. drive a path from the PathPlanner app
    self.drivetrain.turnTo(180),                            # 2. turn to face 180 degrees (backwards)
)
```

- A path command and a turnTo command sit in the same SequentialCommandGroup like any other commands.

## Key ideas

- **Everything is a command.** PathPlanner paths, simple moves, waits and prints all mix freely. You can build an auto in code from any of them.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change turnTo(180) to turnTo(90). Predict which way the robot faces at the end, then run it.

<details>
<summary>Explain this in detail</summary>

The robot ends facing left (90 degrees counterclockwise from the start), at the end of the path. turnTo is an absolute heading, so 90 always means left of the starting direction.

</details>

### Exercise 2

Swap the order of the two commands: put turnTo(180) first and the path second. Predict, then run it.

<details>
<summary>Explain this in detail</summary>

The robot turns to face backward first, and then drive the path. But the drivePath command starts by resetting the robot's position and heading to the path's starting pose, which faces forward (0 degrees), so the robot believes it faces forward even though it is facing backward. It then drives the path as if it were facing forward, and the real robot drives the wrong way. The lesson: drivePath resets the robot's position, so it belongs at the start of an auto, before anything else.

</details>

### Exercise 3

Add a third step after the turn: self.drivetrain.driveDistance(0.5). Predict where the robot ends, then run it.

<details>
<summary>Explain this in detail</summary>

The robot drives another half meter in the direction it now faces, which is back toward the start, so it ends about 0.7 m from the start mark. Each command picks up from where the last one left the robot. driveDistance goes forward relative to the way the robot faces.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

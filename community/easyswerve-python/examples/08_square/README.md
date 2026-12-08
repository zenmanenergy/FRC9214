# 08: Drive a square

## What it does

Four moves, one after another: forward, left, back, right. The robot ends about where it started (time-based moves are never exact, so it may be some centimeters off).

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
copy examples\08_square\robot.py robot.py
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
3. Predict the path: forward, left, back, right, each for 1.5 seconds at 0.25 speed. Each side is 0.25 x 1.5 x 1.5 = 0.56 m long (shorter if the carpet shortens a side). It should end where it started. Draw your predicted path on paper.
4. Put four tape marks on the floor at the corners of the predicted square so you can watch the robot go through them.
5. Enable in Autonomous. The robot drives the four sides, one after another, and stops.
6. Disable. Measure how far the robot ended from the start mark (distance, and which direction). This is the error that adds up over four legs.
7. Run it three times and record each.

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

| Run | End position: ahead of or behind start mark (cm) | Left or right of start mark (cm) | Heading change (degrees) |
|---|---|---|---|
| 1 | | | |
| 2 | | | |
| 3 | | | |

## What you should see

The robot traces a square and ends within about 10 cm of where it started. The error is the sum of small errors in each leg, so it is bigger than the error of one leg.

If it does not:

- The shape is a rectangle: the carpet is narrower than it is long, so the left and right legs are shortened (fitSeconds). That is normal.
- It drifts a lot: time-based moves are approximate. Examples 12 to 14 measure distance instead.

## The code to look at

```python
ahead = carpet.fitSeconds(1.5, forward=0.25)                # 1.5 s, or less to stay on the carpet
side = carpet.fitSeconds(1.5, left=0.25)                    # the carpet is narrow: shorter
return commands2.SequentialCommandGroup(                    # these run one after another:
    self.drivetrain.driveFor(ahead, forward=0.25),          # 1. forward
    self.drivetrain.driveFor(side, left=0.25),              # 2. left
    self.drivetrain.driveFor(ahead, forward=-0.25),         # 3. backward
    self.drivetrain.driveFor(side, left=-0.25),             # 4. right (negative left), back to the start
)
```

- **SequentialCommandGroup** runs commands in order: the next one starts when the one before finishes.
- The whole group is one command, so makeAuto can return it like any other.
- The robot never turns: it slides left and back. A swerve robot doesn't need to turn to drive a square.

## Key ideas

- **Command groups** build big behaviors out of small ones. Almost every real auto is a sequence.
- **Each command finishes on its own** (driveFor after its time), which is what lets the next one start.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change the third leg from forward=-0.25 to forward=-0.15 (only in the driveFor line for the third leg, and in the ahead variable's fitSeconds if you want). Predict where the robot ends, then run it.

<details>
<summary>Explain this in detail</summary>

The third leg is slower, so it only drives back 0.15 x 1.5 x 1.5 = 0.34 m instead of 0.56 m. The robot ends about 0.22 m ahead of the start mark (0.56 - 0.34).

A square closes only if the going leg and the return leg match exactly. This is dead reckoning: you work out where you are from the moves you made, so any difference between the legs shows up as an error at the end.

</details>

### Exercise 2

Delete the fourth leg (the line that drives left=-0.25). Predict where the robot ends, then run it.

<details>
<summary>Explain this in detail</summary>

It ends about 0.56 m to the left of the start, having driven forward, left and back. Each leg is a command, and a SequentialCommandGroup runs only what is in the list, so removing a line removes that leg of the path.

</details>

### Exercise 3

Swap the order: make the second leg left=-0.25 and the fourth leg left=0.25. Predict the shape and where it ends, then run it.

<details>
<summary>Explain this in detail</summary>

The robot goes forward, then right, then back, then left, drawing the square in the other direction, and ends where it started. Each leg is independent, so you can draw any path made of moves along the robot's own axes by changing the order and signs.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

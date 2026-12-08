# 11: Back and forth, again and again

## What it does

Repeat a short back-and-forth move over and over for 8 seconds.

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
copy examples\11_backandforth\robot.py robot.py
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
3. Predict: each trip is forward 1 second and back 1 second (2 seconds), repeated until 8 seconds pass, so 4 trips. The robot should end near the start mark.
4. Enable in Autonomous with the stopwatch. Count the trips and time the whole auto.
5. Disable. Measure how far the robot is from the start mark. This is the error that builds up over 4 trips.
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

| Run | Trips counted | Total time (s) | Distance from start mark (cm) |
|---|---|---|---|
| 1 | | | |
| 2 | | | |
| 3 | | | |

## What you should see

The robot moves forward and back four times in 8 seconds, and ends within about 10 cm of where it started.

If it does not:

- It never stops: withTimeout(8.0) is missing or the group is not wrapped. Disable it with Enter.

## The code to look at

```python
seconds = carpet.fitSeconds(1.0, forward=0.25)              # 1 s, or less to stay on the carpet
backAndForth = commands2.SequentialCommandGroup(            # one trip, saved in a variable:
    self.drivetrain.driveFor(seconds, forward=0.25),        # forward for 1 s...
    self.drivetrain.driveFor(seconds, forward=-0.25),       # ...then back for 1 s
)
return backAndForth.repeatedly().withTimeout(8.0)           # repeat the trip, stop after 8 s
```

- **backAndForth** is a variable holding a command. Giving it a name makes the last line easier to read.
- **.repeatedly()** makes a command that starts it again every time it finishes.
- **.withTimeout(8.0)** makes a command that stops it after 8 seconds, even in the middle of a move.

## Key ideas

- **Decorators** like repeatedly and withTimeout wrap a command to change how it runs. They chain: one after another.
- **Stopping in the middle is safe.** When a command is stopped early, it still runs its cleanup, so driveFor stops the wheels.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change withTimeout(8.0) to withTimeout(4.0). Predict how many trips happen, then count them.

<details>
<summary>Explain this in detail</summary>

Two trips: each trip takes 2 seconds, so 4 seconds is two. repeatedly() runs the group again and again forever, and withTimeout is what stops it. Without the timeout this auto would never end by itself.

</details>

### Exercise 2

Remove .repeatedly() so the return line reads return backAndForth.withTimeout(8.0). Predict what happens, then run it.

<details>
<summary>Explain this in detail</summary>

The robot makes one trip (2 seconds) and then stops, and the auto ends at 2 seconds, since the group finishes before the timeout. The timeout is only an upper limit: whichever happens first, the group finishing or the time running out, ends the command.

</details>

### Exercise 3

Change the 1.0 in fitSeconds to 0.5, and change the speeds to forward=0.5 and forward=-0.5 in the two driveFor lines. Predict the distance of each leg and the number of trips.

<details>
<summary>Explain this in detail</summary>

Each leg lasts 0.5 s at 0.5 speed: 0.5 x 1.5 x 0.5 = 0.375 m, about half a meter at most. A trip takes 1 second, so 8 trips fit in 8 seconds. Faster legs but shorter times give a similar distance with more trips.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

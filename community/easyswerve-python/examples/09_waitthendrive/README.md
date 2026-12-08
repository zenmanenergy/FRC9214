# 09: Wait, then drive

## What it does

Do nothing for 3 seconds, then drive. In a match this keeps your robot out of an alliance partner's way.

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
copy examples\09_waitthendrive\robot.py robot.py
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
3. Have a stopwatch ready. Predict: nothing happens for 3 seconds, then the robot drives forward for 2 seconds.
4. Enable in Autonomous and start the stopwatch at the same moment. Note the time at which the robot starts moving and the time it stops.
5. Disable. Measure the distance from the start mark to the front bumper.
6. Run it three times and record each.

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

| Run | Time until it started moving (s) | Time it kept moving (s) | Distance (m) |
|---|---|---|---|
| 1 | | | |
| 2 | | | |
| 3 | | | |

## What you should see

The robot sits still for about 3 seconds, drives forward for about 2 seconds, and stops. The distance matches example 02.

If it does not:

- It moves immediately: the WaitCommand is not in the group. Check the code.
- The wait is longer or shorter than 3 s by a lot: you may have started the stopwatch late.

## The code to look at

```python
seconds = carpet.fitSeconds(2.0, forward=0.25)              # 2 s, or less to stay on the carpet
return commands2.SequentialCommandGroup(                    # these run one after another:
    commands2.WaitCommand(3.0),                             # 1. do nothing for 3 seconds
    self.drivetrain.driveFor(seconds, forward=0.25),        # 2. then drive forward for 2 seconds
)
```

- **WaitCommand(3.0)** is a command that does nothing and finishes after 3 seconds. In a sequence, it delays everything after it.

## Key ideas

- **Waiting is a command too.** Anything that takes time can be a step in a sequence.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change WaitCommand(3.0) to WaitCommand(1.0). Time it with the stopwatch. Is the delay what you expected?

<details>
<summary>Explain this in detail</summary>

The robot starts moving after about 1 second. WaitCommand does nothing for the time you give it, then finishes, and the next command in the group starts. In a match you might wait for another robot to get out of the way.

</details>

### Exercise 2

Swap the two lines: put the driveFor line before the WaitCommand. Predict the order of events, then run it.

<details>
<summary>Explain this in detail</summary>

The robot drives forward for 2 seconds first, then stops and waits 3 seconds, and the auto finishes. The order of the lines is the order of events in a SequentialCommandGroup. The robot looks the same during the wait because stopping and waiting both leave the wheels still.

</details>

### Exercise 3

Add a line at the end of the group: self.drivetrain.driveFor(seconds, forward=-0.25). Predict the result, then run it.

<details>
<summary>Explain this in detail</summary>

The robot waits, drives forward, then drives back about the same distance and ends close to the start. Adding a command to the end of a group adds a step to the auto.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

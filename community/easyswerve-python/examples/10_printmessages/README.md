# 10: Print messages

## What it does

Print messages in the console while an auto runs, to see which step it's on.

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
- The Driver Station console (or the VS Code terminal) to read the messages

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\10_printmessages\robot.py robot.py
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
3. Open the console where you can see it: the terminal in VS Code after deploying (it shows what the robot prints), or the Messages area in the Driver Station.
4. Enable in Autonomous and watch the console and the robot together. Write down the order in which things happen: messages and robot motion, with times from a stopwatch.
5. Disable. Measure the distance from the start mark to the front bumper.
6. Run it twice more. The order of messages and motion should be the same every time.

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

| What I saw, in order (with time in seconds) | Time |
|---|---|
| Auto started | |
| (what next) | |
| Driving forward | |
| (robot starts moving) | |
| Auto finished | |

## What you should see

The console shows: Auto started, then 1 second later Driving forward (and the robot starts moving), then Auto finished once it stops.

If it does not:

- No messages appear: check you are watching the right place (the terminal only shows what the robot prints after a deploy, and press Ctrl+C only to stop watching).

## The code to look at

```python
seconds = carpet.fitSeconds(1.5, forward=0.25)              # 1.5 s, or less to stay on the carpet
return commands2.SequentialCommandGroup(                    # these run one after another:
    commands2.PrintCommand("Auto started"),                 # print a message (shows in the console)
    commands2.WaitCommand(1.0),                             # wait 1 second
    commands2.PrintCommand("Driving forward"),              # say what's next
    self.drivetrain.driveFor(seconds, forward=0.25),        # drive forward for 1.5 s
    commands2.PrintCommand("Auto finished"),                # the last step
)
```

- **PrintCommand** prints a message and finishes right away.
- The messages come out in order, with the drive in between.

## Key ideas

- **Debugging.** When an auto does something unexpected, printing at each step shows how far it got.
- **Not every command moves something.** Commands can print, wait, change settings, anything.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change the text of one of the PrintCommand lines to something that describes what you are doing. Run it. Why is printing useful when the robot misbehaves?

<details>
<summary>Explain this in detail</summary>

The console shows your new text at that point of the auto. Printing is the simplest debugging tool: it shows which step the code is on when the robot does something unexpected. If the robot sits still and "Driving forward" never appears, the problem is before that step, not in the driving.

</details>

### Exercise 2

Move the PrintCommand("Driving forward") line to after the driveFor line. Predict what the console shows while the robot moves, then run it.

<details>
<summary>Explain this in detail</summary>

The message now prints after the robot has finished driving, not before. The group runs its commands in order, so a print before a drive tells you the drive is about to begin, and a print after tells you it is done. Place prints where they answer your question.

</details>

### Exercise 3

Add a line before the return: print("seconds is", seconds). Run it on a short carpet and on a longer one if you can. What does it show?

<details>
<summary>Explain this in detail</summary>

It prints the number of seconds that fitSeconds chose, shown in the console once when the auto is built (not while it runs). If the carpet is too short, the number is smaller than 1.5. A regular print statement runs when the line is reached, which here is when the auto is built; a PrintCommand runs when the auto reaches that step.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

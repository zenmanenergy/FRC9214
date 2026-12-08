# 15: Drive, then lock the wheels

## What it does

Drive to a spot, then lock the wheels in an X so other robots can't push yours away.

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
copy examples\15_stopandlock\robot.py robot.py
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
3. Predict: the robot drives 2 m (or less), then the wheels turn into an X and hold there until the auto ends.
4. Enable in Autonomous. When it stops, look at the wheels: they should form an X.
5. While it is still enabled, try to push the robot gently by hand. It should resist. Write down how it feels.
6. Disable, then push again. Disabling releases the wheels (they stop holding). Write down the difference.
7. Run it twice more. Measure the stopping distance from the start mark each time.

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

| What I did | What happened |
|---|---|
| Wheels formed an X? | |
| Pushed while enabled: resisted? | |
| Pushed after disabling: resisted? | |
| Distance driven (m) | |

## What you should see

The robot drives, stops, and its wheels form an X that resists being pushed for as long as the auto is enabled.

If it does not:

- The wheels do not form an X: check the module zeros (setup step 4).
- It rolls when pushed even while locked: the auto may have ended (disabled), or a motor is in coast mode.

## The code to look at

```python
meters = carpet.fitMeters(2.0)                              # 2 m, or less to stay on the carpet
return commands2.SequentialCommandGroup(                    # these run one after another:
    self.drivetrain.driveDistance(meters),                  # 1. drive that far
    self.drivetrain.lockWheels(),                           # 2. wheels in an X; holds until the auto ends
)
```

- **lockWheels** points the four wheels in an X. Pushing the robot in any direction pushes some wheels sideways, which resists.
- **lockWheels never finishes on its own.** It holds until something stops it: the end of autonomous, or another command that needs the drivetrain.

## Key ideas

- **Commands that never finish** are fine at the end of a sequence. In the middle, they'd block everything after them.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Replace self.drivetrain.lockWheels() with self.drivetrain.stop(). Predict what changes, then push the robot after it stops.

<details>
<summary>Explain this in detail</summary>

The robot stops, but the wheels stay pointing straight, so it can be pushed forward and backward. stop() just stops the wheels, while lockWheels() turns them into an X so the robot cannot roll in any direction. Locking is useful at the end of a match to avoid being pushed.

</details>

### Exercise 2

Change self.drivetrain.lockWheels() to self.drivetrain.lockWheels().withTimeout(3.0). Push the robot at 1 second after it stops, and again at 5 seconds. What do you feel?

<details>
<summary>Explain this in detail</summary>

At 1 second the wheels are locked and resist. After 3 seconds the lock command ends, so the auto ends and the wheels are released. withTimeout ends a command that would otherwise never finish. Without it, lockWheels holds until the auto is cancelled or the robot is disabled.

</details>

### Exercise 3

Change carpet.fitMeters(2.0) to carpet.fitMeters(1.0). Run it three times. How much does the stopping point vary?

<details>
<summary>Explain this in detail</summary>

The robot stops within about 1 to 2 cm every time. The lock itself does not change the distance, since it only starts after the drive ends. The measured distance comes from the wheel encoders, and locking holds the position the robot already reached.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

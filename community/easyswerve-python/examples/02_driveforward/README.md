# 02: Drive forward

## What it does

The simplest possible auto: drive straight forward for 2 seconds at quarter speed, then stop. If the practice carpet is too short for 2 seconds, it stops sooner.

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
copy examples\02_driveforward\robot.py robot.py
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
3. Predict the distance before you run it: speed fraction x MAX_SPEED_MPS x seconds. With forward=0.25, MAX_SPEED_MPS = 1.5 and 2 seconds, that is 0.25 x 1.5 x 2 = 0.75 m. Write your prediction in the table.
4. Enable in Autonomous. The robot drives forward for 2 seconds and stops. Look at the console: if the carpet was too short for 2 seconds it says the move was shortened.
5. Disable. Measure from the start mark on the floor to the same point on the front bumper's edge, in millimeters. Measure sideways drift too: from the side line to the robot's left side at the front and at the back.
6. Run it three times, putting the robot back on the start mark each time. Record each result.
7. Work out the average distance and compare with your prediction.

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

| Run | Predicted distance (m) | Measured forward distance (m) | Sideways drift (cm) |
|---|---|---|---|
| 1 | | | |
| 2 | | | |
| 3 | | | |

## What you should see

The robot drives straight forward, stopping a bit short of your prediction (the robot needs a moment to speed up, so the measured distance is less than speed x time, usually about 5 to 15 percent less). The three runs agree within a few centimeters.

If it does not:

- It drives backward: all four wheels may have been zeroed backward (setup step 4).
- It curves to one side: one wheel is off (setup steps 4 and 5).
- The console says the move was shortened: the carpet is too short for 2 seconds at this speed. That is normal; the distance is then limited by the carpet.

## The code to look at

```python
seconds = carpet.fitSeconds(2.0, forward=0.25)              # 2 s, or less to stay on the carpet
return self.drivetrain.driveFor(seconds, forward=0.25)      # 2 seconds forward at 0.25 (quarter) speed
```

- **carpet.fitSeconds(2.0, forward=0.25)** is 2 seconds, or less if driving that long at that speed would take the robot off the practice carpet. easyswerve/carpet.py works it out from CARPET_LENGTH_M and CARPET_WIDTH_M in robot_settings.py, the robot's size and MAX_SPEED_MPS. On a big floor, set CARPET_LENGTH_M = None and it is always 2 seconds. When it shortens a move, the console says so.
- **driveFor** is a command: drive at a fixed speed for some seconds, then stop.
- **2.0** is the time in seconds.
- **forward=0.25** is the speed as a fraction of top speed. Top speed is MAX_SPEED_MPS in robot_settings.py (1.5 m/s to start), so 0.25 is about 0.38 m/s.
- **makeAuto returns the command**, and autonomousInit starts it. You don't call anything in a loop yourself: the scheduler does that.

## Key ideas

- **Speeds are fractions.** 1.0 is full speed, 0.5 half, 0.25 quarter. That way the same code works on a fast or slow robot.
- **Time-based moves are approximate.** The robot needs a moment to speed up, so the distance is a bit less than speed x time.
- **A command that finishes stops the robot.** driveFor stops the wheels when its time is up.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change forward=0.25 to forward=0.5 in the driveFor line (and in the fitSeconds line above it, so they match). Predict the new distance first, using speed x MAX_SPEED_MPS x seconds. Then run it and measure.

<details>
<summary>Explain this in detail</summary>

The prediction is 0.5 x 1.5 x 2 = 1.5 m, twice as far, because the distance is proportional to the speed fraction. If the console says the move was shortened, the carpet was the limit, and the robot stopped sooner.

The measured distance will probably be a bit under the prediction. The robot has to accelerate from zero, and the commanded speed is not reached instantly. Time-based moves are approximate. That is the reason later examples (12 and onward) measure distance with the wheel encoders instead of guessing from time.

</details>

### Exercise 2

Change the time 2.0 to 1.0 in both lines (fitSeconds and driveFor). Predict, run, and measure. Is the distance half of the 2 second distance? Compare the ratio with your prediction.

<details>
<summary>Explain this in detail</summary>

The distance is a little less than half, not exactly half. The robot spends the same amount of time speeding up in both runs, and that start-up phase covers less distance than it would at full speed. In a short run, the start-up is a larger share of the whole run, so the ratio is below 0.5.

You can see this in your numbers: measured distance divided by predicted distance is smaller for the short run than for the long one.

</details>

### Exercise 3

Open robot_settings.py and change MAX_SPEED_MPS = 1.5 to MAX_SPEED_MPS = 0.75. Do not change robot.py. Deploy and run, and measure the distance. Then put it back to 1.5.

<details>
<summary>Explain this in detail</summary>

The robot drives about half as far. forward=0.25 is a fraction of the top speed, and the top speed is MAX_SPEED_MPS, so halving it halves the real speed to about 0.19 m/s, and the distance in 2 seconds to about 0.375 m.

This is why speeds in the code are fractions: the same code works on a fast or slow robot, and one number in robot_settings.py sets the limit for everything. It is also a safety feature, because every example, auto and path respects MAX_SPEED_MPS.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

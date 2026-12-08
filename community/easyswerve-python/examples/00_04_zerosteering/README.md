# Setup step 4: Zero the steering encoders

## What it does

Teach the robot which way each wheel points. The steering encoders measure angle, but they don't know where "straight" is until you show them. Do this on a new robot, and again whenever a module or encoder is taken apart.

## Before you start

You need:

- Setup steps 0 to 3 done. In particular step 3 must be finished: if you changed encoder_reversed or encoder_dio after your last zeroing, zero again now.
- Each module has a 3 mm hex key (Allen key) that fits the zeroing hole on top of the module.
- An Xbox controller (to press Back), or use the dashboard button.

Equipment:

- Four 3 mm hex keys (one per module)
- A straight edge at least 40 cm long (a meter stick or a straight board)
- A tape measure
- A pen and the tables below

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\00_04_zerosteering\robot.py robot.py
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

Part 1: Zero the wheels.

1. Robot Disabled. The robot can be on blocks or on the floor.
2. At each module, push the 3 mm hex key into the hole on top of the module.
3. Turn the wheel by hand until the key drops in about 6 mm deeper and stops. The wheel is now locked in its zero position.
4. Look at all four wheels from above. They should form an X: front left and back right lean one way, front right and back left the other. Check that the bevel gear is on the same side on all four modules.
5. Leave all four keys in. Press Back on the controller (or the Calibrate/Zero steering encoders button on the dashboard).
6. The console prints "zeroed and saved" and a backup line starting with STEERING_ZEROS_DEG. Copy that whole line into robot_settings.py (replace the STEERING_ZEROS_DEG = None line) and save it. This backup is used if the roboRIO is reimaged.
7. Take out all four hex keys. Put them somewhere you will not lose them: you cannot enable the robot with keys in.
8. Read the printed wheel angles (every 2 seconds). They should be about FL 45, FR -45, RL 135, RR -135. Write them in the table.

Part 2: Verify the wheels are really straight (this is the check that matters).

1. Deploy again (step A.6) so the robot restarts and loads the saved zeros. The console says whether it loaded the saved zeros or the backup. Write down which one.
2. Put the robot on the floor, on the practice carpet, facing the long way. Clear space about 2 m in front and behind.
3. Before enabling, look from above at each wheel. Hold the straight edge flat against the side of one wheel's tread so it touches the wheel at the front and the back of the tread.
4. Measure the gap between the straight edge's far end and the robot frame (parallel to the robot's side) at the front of the wheel and at the back of the wheel. Subtract: front gap minus back gap. If it is less than 3 mm over the length you measured, that wheel is straight within about 0.5 degrees.
5. Do this on all four wheels. Write the front and back gaps in the table. A wheel that is off by more than 3 mm over 40 cm needs rezeroing.
6. Enable in Autonomous. The robot drives slowly forward for 1.5 seconds. Watch: it should drive in a straight line, not drift to one side, and the wheels should not turn while driving. Mark where it ends with tape and measure how far it ended to the left or right of where it started. Write it down.

Part 3: Check that the angles can tell you the problem.

1. With the robot disabled, turn one wheel by hand about 30 degrees, and read the angle printed in the console. It should change by about 30 degrees.
2. Put it back to straight and check that it prints the original angle (within about 1 degree).

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Module | Angle printed after zeroing (about) | Front gap (mm) | Back gap (mm) | Difference (mm) | OK (under 3 mm)? |
|---|---|---|---|---|---|
| FL (expect 45) | | | | | |
| FR (expect -45) | | | | | |
| RL (expect 135) | | | | | |
| RR (expect -135) | | | | | |

Zeros loaded after restart (saved on the roboRIO, or the backup): ______

Drive check: ended ____ cm to the left or right of the start line over 1.5 s.

## What you should see

After zeroing the printout shows about FL 45, FR -45, RL 135, RR -135 (not 0: REV's code allows for the hex-key pocket being 45 degrees off straight). After removing the keys and restarting, all four wheels are straight when measured with the straight edge, and the robot drives straight ahead in the check.

If it does not:

- A wheel is clearly crooked after zeroing: the hex key did not seat all the way (it should drop about 6 mm deeper), or the bevel gear is on the wrong side on that module. Turn it, seat the key again, press Back again.
- The robot drives in a slight curve in the check: one wheel is off. Use the straight-edge test to find which, then zero again with all four keys fully in.
- The robot drives backward in the check: all four wheels were zeroed with the bevel gear on the wrong side. Rezero with the bevel gears all on the other side.

## The code to look at

```python
zero = self.drivetrain.zeroSteeringCommand()                  # a command: save the wheel angles as zero
self.controller.back().onTrue(zero)                           # press Back (DISABLED, hex keys in)
```

```python
rad = module.getState().angle.radians()                   # which way the wheel points (radians)
degrees.append(math.degrees(rad))                         # the same, in degrees (0 = straight ahead)
```

```python
return self.drivetrain.driveFor(1.5, forward=0.15)            # check: drive slowly; all wheels straight?
```

- **zeroSteeringCommand** reads all four steering encoders and saves those readings as each wheel's zero. It's the same as the dashboard's Calibrate button.
- **It works while disabled.** Most commands don't run while disabled; this one is made to, because the wheels must not move while you zero them.
- **disabledPeriodic** runs 50 times a second while disabled. Here it prints each wheel's angle every 2 seconds, so you can watch the zeroing work.
- **The auto is the check:** driving slowly forward, every wheel should point straight ahead.

## Key ideas

- **Absolute encoders** know the wheel's angle the moment the robot turns on, but each encoder is mounted at some random rotation. The zero is the reading when the wheel is in a known position: that's what the hex key sets.
- **Saved, with a backup.** The zeros are saved in a file on the roboRIO and loaded every time the robot starts; redeploying code doesn't erase them. The console also prints a line, STEERING_ZEROS_DEG = {...}. Paste it into robot_settings.py: if the roboRIO is ever reimaged and the saved file is lost, the robot uses that backup instead.
- **The hex-key position is an X.** After zeroing, the printout shows FL 45, FR -45, RL 135, RR -135, not 0. That's expected: REV's code knows the hex-key pocket sits 45 degrees off straight, and allows for it.
- **On the real robot:** robot disabled, push a 3 mm hex key into the hole on top of each module, turn the wheel by hand until the key drops about 6 mm deeper, leave all four keys in, then press Back. Remove the keys before enabling.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

In robot.py of this step, find the check auto: return self.drivetrain.driveFor(1.5, forward=0.15). Change forward=0.15 to forward=-0.15 and run it in Autonomous. Predict which way the robot drives and whether the wheels still look straight.

<details>
<summary>Explain this in detail</summary>

With a negative forward value the robot drives backward. The wheels still point straight ahead (the zero is the same), but the drive motors spin the other way. The sign of forward means "toward the front of the robot" for positive and "toward the back" for negative.

This shows that steering angle (which way the wheel points) and drive direction (which way it spins) are separate. Zeroing fixes the first. If a robot drives backward when told to go forward, the wheels were zeroed 180 degrees off, not a driving bug.

</details>

### Exercise 2

Find the line that prints the wheel angles every 2 seconds in disabledPeriodic (it compares against 2.0). Change the 2.0 to 0.5 and watch the console while you turn one wheel by hand. What is better and what is worse?

<details>
<summary>Explain this in detail</summary>

With 0.5 you get a new line four times as often, so you see the angle follow your hand more smoothly, but the console fills up faster and is harder to read afterward. With 2.0 you see only a snapshot every 2 seconds.

disabledPeriodic runs 50 times a second while disabled, and the if statement makes it print only when enough time has passed. Choosing how often to print is a balance between detail and clutter.

</details>

### Exercise 3

Zero the wheels again, but this time put only THREE hex keys in and leave one wheel pointing about 20 degrees away from its zero. After zeroing, remove the keys and run the check auto. Predict what happens, then check with the straight edge. Then redo it correctly.

<details>
<summary>Explain this in detail</summary>

The module with no key was zeroed at the wrong angle, so the robot believes that wheel is straight when it is really about 20 degrees off. In the check drive the robot will not go straight: three wheels pull one way and one pulls another, so it curves and scrubs the carpet.

The straight edge from Part 2 would show a gap difference of about 146 mm over 40 cm for a 20 degree error (40 cm times the tangent of 20 degrees is about 14.6 cm), which is easy to see. The lesson: zeroing is only as good as the position the wheels are physically in when you press Back. The sensor cannot know.

</details>

Next: [00_05_steeringangles](../00_05_steeringangles/README.md)

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

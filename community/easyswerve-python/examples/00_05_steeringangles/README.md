# Setup step 5: Point all four wheels the same way

## What it does

The "do the wheels turn in sync, to the right angle" test. Now the steering uses its PID: every wheel is told to point the same way (straight, left, right, diagonal, backwards) and the console shows how close each one got and how long it took to settle. All four should end up parallel, within a couple of degrees, at about the same time.

## Before you start

You need:

- Setup steps 0 to 4 done. Step 3 made the motor and encoder agree, and step 4 zeroed the wheels. If you skipped step 4, the wheels will point the wrong way here.
- An Xbox controller in slot 0, or use Autonomous.
- A charged battery.

Equipment:

- A robot stand or blocks, wheels off the floor
- A straight edge or a long meter stick
- A tape measure
- A phone stopwatch (optional)
- A pen and the table below

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\00_05_steeringangles\robot.py robot.py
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

1. Put the robot on blocks, wheels in the air.
2. Enable in Teleoperated. Press D-pad up. All four wheels should turn to point straight ahead.
3. Verify with the straight edge. For each wheel, hold the straight edge against the side of its tread, and measure the gap between the straight edge's two ends and the robot frame. The two gaps should match within 3 mm over 40 cm (about 0.5 degrees). Write the difference in the table.
4. Press D-pad left. All four wheels turn to 90 degrees (pointing left, sideways). Check them with the straight edge in two ways. First, the two front wheels now point along the same line, so lay the straight edge flat against the same face of both front treads: it should touch both treads along their whole length with no gap. Do the same for the two rear wheels. Second, measure the gap at both ends of each tread to the frame, like step 3. If a wheel is off, go to "If one wheel is a little off" below before you go on.
5. Press D-pad right (-90 degrees) and D-pad down (180 degrees, pointing backward). Check them the same way.
6. Watch the console after each press. For each wheel it prints where the wheel points and how far off it is, in degrees, and how long it took to settle. Write them down. Settling means it got within 2 degrees and stayed there.
7. Press each direction three times. Record the settling time each time for one wheel. Are they the same each time?
8. Try Autonomous: it goes through all directions in order (0, 90, -90, 45, 180, 0). Watch all four wheels: they should move together and arrive at nearly the same time.
9. Look for one wheel that is slower than the others, or one that overshoots and wobbles. Turn that module by hand with the robot off and feel for rubbing.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Direction | FL error (deg) | FR error | RL error | RR error | Slowest wheel's settle time (s) | All four parallel? (straight edge) |
|---|---|---|---|---|---|---|
| 0 (ahead) | | | | | | |
| 90 (left) | | | | | | |
| -90 (right) | | | | | | |
| 180 (back) | | | | | | |

## What you should see

All four wheels end parallel within about 2 degrees, and they settle at about the same time (within a few tenths of a second of each other). Every wheel agrees with the straight edge.

If it does not:

- A wheel is off by a large fixed amount in every direction: its zero is wrong. Go back to step 4.
- A wheel points exactly backward compared with the others: its bevel gear was on the wrong side when zeroed (step 4).
- One wheel is slow or never settles: the module is binding, a belt or chain is loose, or the steering PID is not tuned yet (step 7).
- One wheel is straight at 0 but a bit off at 90 or 180: see the section If one wheel is a little off, below.
- A wheel jitters back and forth around the target and the console says CHATTER: see the section If a wheel chatters and never settles, below.

## The code to look at

```python
for name, module in self.drivetrain.modules:                         # repeat for each of the 4 modules
    now = module.angleRelativeToRobotDeg()                           # where it points now
    self.distance[name] = abs(angleError(degrees, now))              # how far it has to go
    module.pointAt(degrees)                                          # steer there (with PID)
```

```python
actual = module.angleRelativeToRobotDeg()                        # where it points now
error = angleError(degrees, actual)                              # how far off it is
if abs(error) > CLOSE_DEG:                                       # not close yet?
    self.lastOff[name] = now - self.startTime                    # remember when
```

```python
speeds = {}                                                          # module -> turning speed (degrees per second)
for n, t in self.arrived.items():                                    # for each wheel that settled
    if t > 0:
        speeds[n] = self.distance[n] / t                             # distance / time = speed
```

- **pointAt(degrees)** steers one wheel to an angle relative to the robot (0 = straight ahead, 90 = left) with the PID, and keeps the drive motor still.
- **angleRelativeToRobotDeg()** is where the code THINKS the wheel points. If the zeros are wrong, this can be perfect while the real wheel points somewhere else. That's why you also look.
- **Settled** means it got within 2 degrees and stayed there. The code remembers the last time each wheel was outside 2 degrees.
- **Turning speed** (degrees moved divided by time) is fair to compare between wheels; plain time isn't, because some wheels have farther to turn.

## Key ideas

- **Code belief vs. reality.** Sensors only measure what they measure. Zeroing is what connects the encoder's numbers to the real wheel.
- **In sync** means each wheel responds the same way to the same command. A wheel that settles much slower is often binding, has a loose belt, or a different gear ratio.
- **Bevel gear side.** EasySwerve wheels zeroed with the bevel gear on the wrong side point exactly backwards. They'd still drive, but backwards, which looks like a backwards drive motor.

## If one wheel is a little off: find out why, then fix it

Is it a problem at all? The code counts a wheel as "there" when it is within 2 degrees. Over a 40 cm straight edge, 2 degrees is a gap difference of about 14 mm, and 0.5 degrees is about 3.5 mm. To turn a gap difference into degrees: difference in mm, divided by the length in mm, times 57. Example: 10 mm over 400 mm is 10 / 400 x 57 = about 1.4 degrees. Under 2 degrees is fine for driving. Over 2 degrees, do the checks below in order. Do not skip ahead: each one tells you which fix to use.

Check 1: Is the measurement right?

1. Press D-pad left again. Measure the same wheel again, and also check it with the two-front-wheels straight edge test from step 4. The frame itself may be a few millimeters out of square, so a wheel can look off against the frame when it is really fine.
2. Write the result in the table below (row "Measured again").

Check 2: What does the console say, and is it the same every time?

1. Press D-pad up, then left, then up, then left, then up, then left. After each press write down the console line for the bad wheel: where it points and how far off it is.
2. Look at the numbers:
   - The error is the same each time (for example always +4): something fixed is wrong. Go to Check 3.
   - The error is different each press (for example +1, -3, +4): the wheel is not settling in the same place. That is play (slop) in the module or a loose belt. Go to Fix C.
   - The console says off by more than 2 degrees and the wheel really is that far off: the wheel never got there. Turn the module by hand with the robot disabled and feel for rubbing, then see Fix C. Also raise seconds=1.5 to seconds=3 in pointAll to see if it only needed more time.
   - The console says off by less than 1 degree, but the wheel is clearly crooked on the straight edge: the code thinks the wheel is where it should be, but the real wheel is somewhere else. Go to Check 3.

Check 3: Does the error grow with the angle?

1. Press D-pad up (0), then D-pad left (90), then D-pad down (180). At each one, measure the bad wheel with the straight edge and convert to degrees (formula above). Write the three numbers in the table.
2. Look at the pattern:
   - The same error at all three angles (for example 3 degrees each time): the zero is wrong by a fixed amount. Go to Fix A.
   - Zero error at 0, a small error at 90, about double at 180: the encoder reading and the real wheel drift apart as the wheel turns. The encoder is slipping on its shaft or is the wrong model. Go to Fix B.
   - Not at 0, a different error at 90 and 180, with no pattern: play in the module. Go to Fix C.

The fixes:

Fix A: zero again. Setup step 4 zeroes all four wheels at once, so do all four. Disable the robot. Push all four hex keys in until each drops about 6 mm deeper and stops (turn the wheel a little by hand until it does). Check all four bevel gears are on the same side. Press Back on the controller. Copy the new STEERING_ZEROS_DEG line from the console into robot_settings.py. Take all four keys out. Deploy again and run this example. Measure the bad wheel at 0, 90 and 180 again.

Fix B: check the encoder. Disable the robot and turn it off. Look at the Through Bore Encoder on the bad module: it must be seated fully on its shaft, with no wobble, and its screw or retaining piece snug. Wiggle the encoder cable at both ends. Then open robot_settings.py and check that ENCODER_VERSION in robot_settings.py (1 = REV-11-1271, 2 = REV-11-3174) matches every encoder on the robot, because one different encoder reads wrong. After any change, zero again (Fix A). To check the encoder alone, deploy 00_02_encodersbyhand, turn the bad wheel by hand until it matches the straight edge at 90 degrees, and read the angle it prints. It should say about 90 (or -90 if you turned it the other way). If it is off by several degrees at 90 but right at 0, the encoder or its mount is the problem, not the steering code.

Fix C: remove the play. With the robot off, hold the wheel and try to twist the module back and forth. Any click or free movement means a loose belt, a loose bevel gear, or a loose bolt in the steering stage. Tighten it as the build instructions say. Zero again (Fix A) after anything is loosened and tightened, because the wheel can move on its shaft.

After any fix, run the whole test again: press D-pad up, left, right, down, and measure the bad wheel each time.

Write down for the one bad wheel (name it: ______):

| Test | Console: points at (deg) | Console: off by (deg) | Gap difference measured (mm) | Degrees (mm / length x 57) |
|---|---|---|---|---|
| Measured again (left) | | | | |
| Up (0) | | | | |
| Left (90) | | | | |
| Down (180) | | | | |
| Left, press 2 | | | | |
| Left, press 3 | | | | |
| After the fix: left (90) | | | | |

## If a wheel chatters and never settles

Chatter means the wheel keeps twitching back and forth around the target and never rests. You can see it, hear it as a buzz, and the console now says it: a line ends with CHATTER and a count of reversals (the wheel changed direction that many times in the last half second) and how wide the twitch was in degrees.

Step 1: read the gains line.

1. Restart the robot code (deploy again), or look in the console at the top for the line that starts with [drive] gains. Find steer P and kS. Write them down: steer P ____ and steer kS ____ V, and the word in brackets at the end (REV template defaults means no tuning has been saved; anything else means tuning was saved on the roboRIO from an earlier run).
2. Press D-pad up a few times and note which wheels chatter: ______.

Step 2: pick the branch.

- kS is 0.000 (the friction push is off). The cause is not the friction push. Go to Branch B.
- kS is more than 0 (an autotune saved it). Go to Branch A. This is the most likely cause on a robot that has been through setup steps 7 and 8.

Branch A: the friction push is flipping direction.

The friction push is a small extra voltage that points toward the target whenever the wheel is more than a small distance away from it (the deadband). The NEO's built-in sensor reads in steps of about 0.43 degrees at the wheel. With the old deadband of 0.25 degrees, the wheel was always at least one step away, so the push flipped direction every loop and the wheel buzzed. The deadband in easyswerve/drivetrain/constants.py (kSteerFrictionDeadbandDeg) is now 0.9 degrees, about two steps. Deploy and run again. It should rest.

To prove it was the push: press the Autotune/Reset to defaults button on the dashboard (it deletes the saved tuning and uses the starting gains), deploy, and run again. If the chatter stops, the push was the cause. Run the autotune again afterwards (setup step 8) if you want your tuning back.

Branch B: something else makes it jitter.

Try these in order and test D-pad up and left after each one:

1. A battery that is charged. A weak battery makes the voltage sag and the SPARK correct over and over.
2. The wiring for the steering encoder (three wires: signal, 5 V, ground) on its DIO port. Wiggle each end while the console watches. The code prints a warning when the encoder loses its signal.
3. Play in the module. With the robot off, hold the wheel and twist the module back and forth. If it clicks or moves freely, a belt or gear is loose. The wheel chases the target through the gap and never settles.
4. The steer P. If P is above about 5, lower it. The starting value is 1.0. Setup step 7 measures a good value.

Write down:

| Wheel | steer P | steer kS | CHATTER reversals | Width (deg) | Stops after the fix? |
|---|---|---|---|---|---|
| FL | | | | | |
| FR | | | | | |
| RL | | | | | |
| RR | | | | | |

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

In makeAuto add a fifth direction: after self.pointAll(45) add self.pointAll(-45). Deploy and run in Autonomous. Predict where the wheels point at that step, and how far each wheel turns to get there from 45.

<details>
<summary>Explain this in detail</summary>

-45 degrees is 45 degrees to the right of straight ahead. From 45 (left diagonal) to -45 (right diagonal) each wheel turns 90 degrees. pointAll takes an angle relative to the robot: 0 is straight ahead, positive is counterclockwise (left), and negative is clockwise (right).

The code takes the shortest way around, so turning from 180 to -90 is 90 degrees, not 270. The helper angleError handles that wrap-around.

</details>

### Exercise 2

Change CLOSE_DEG = 2.0 to CLOSE_DEG = 0.5. Deploy and press D-pad up and D-pad left a few times. Does every wheel still report that it settled? What does that tell you about the sensor?

<details>
<summary>Explain this in detail</summary>

With 0.5 degrees some wheels may never be counted as settled, or settle much later. The NEO's built-in sensor reports in steps of about 0.43 degrees (42 counts per motor turn through the 20 to 1 steering gearing), so staying within 0.5 degrees means within about one count of the target. A tiny bump moves it out of that band.

CLOSE_DEG is the definition of arriving. A stricter definition means longer settle times and more "never settled" results. Choose a definition that matches what you can actually measure.

</details>

### Exercise 3

Add a new button in robotInit: copy the D-pad down line and change it to self.controller.a().onTrue(self.pointAll(135)). Deploy. Press A and use the straight edge to verify the wheels at 135 degrees. What angle should each wheel make with the straight-ahead direction?

<details>
<summary>Explain this in detail</summary>

135 degrees means the wheels point backward and to the left: half of the way between straight left (90) and straight back (180). They should look like a diagonal pointing toward the back-left corner, 135 degrees counterclockwise from forward.

To verify, hold the straight edge against the tread. The wheel and the robot's side form an angle of 135 degrees measured counterclockwise, which is the same as 45 degrees away from the back direction. Making a new button shows how the same command (pointAll) can be reused with any angle.

</details>

Next: [00_06_driveonebyone](../00_06_driveonebyone/README.md)

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

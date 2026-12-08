# Setup step 2: Turn the wheels by hand

## What it does

Check the sensors before any motor runs. You turn a module's steering, or roll a wheel, by hand; the robot says which module it thinks moved, and which way. That proves each steering encoder is on the DIO port robot_settings.py says, each one counts the right way, and each drive SPARK MAX belongs to the module the settings say.

## Before you start

You need:

- Setup steps 0 and 1 done: robot_settings.py is filled in and the check-up (step 1) shows every encoder and SPARK MAX as OK. If you have not done step 1, deploy this step anyway: it also prints which port or module it sees.
- The robot powered on and Disabled. No controller needed. Nothing drives the motors, so it is safe to do on a table with the wheels off the ground.

Equipment:

- A pen and the table below
- A small piece of tape to mark one steering gear or the module's top, so you can count full turns

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\00_02_encodersbyhand\robot.py robot.py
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

Everything here is done by hand with the robot Disabled. Turn slowly: the motors resist a little because they are in brake mode, and moving fast could make the numbers jump.

For each module in this order: front left (FL), front right (FR), rear left (RL), rear right (RR):

1. Look at the robot from above. Put a small piece of tape on top of the module, on the part that rotates with the wheel, as a pointer.
2. Slowly turn the module's steering about a quarter turn (90 degrees) counterclockwise as seen from above. Stop and hold still for one second.
3. Read the console. After the module stops moving it prints one line, for example "FL steering encoder 90 degrees counterclockwise". Write down the name and the direction it printed.
4. Turn the steering back clockwise about a quarter turn, hold still, and read the line again. It should say CLOCKWISE this time.
5. Now roll the wheel forward by hand about 10 centimeters (the top of the wheel moving toward the front of the robot). Read the line: it should print "FL wheel" with the distance. Write it down.
6. Compare with the tape measure: roll the wheel until you have moved the robot's tread exactly 10 cm along the table (measure it), then compare with the distance printed. They should be close. If they are very different, WHEEL_DIAMETER_M is far off (setup step 10 fixes it).
7. Repeat for the next module.

Then do the full-turn test on one module: turn the steering slowly through one complete turn (360 degrees, using your tape pointer to see when you are back at the start). The printed total should be near 360.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Module | Steering CCW printed (module, direction) | Steering CW printed | Wheel roll printed (module, meters) | Everything matches? |
|---|---|---|---|---|
| FL | | | | |
| FR | | | | |
| RL | | | | |
| RR | | | | |

Full turn total on one module (should be near 360): ______

## What you should see

Turning module X counterclockwise prints "X steering encoder ... counterclockwise" with the same name X, and rolling that module's wheel prints "X wheel". Each module's clockwise turn prints CLOCKWISE.

If it does not:

- You turned FL and it printed another name (for example RR): those two encoders are plugged into each other's DIO ports. Change the encoder_dio numbers in robot_settings.py (swap the two), deploy, and test both again.
- The name is right but the direction is backwards (you turned counterclockwise and it says CLOCKWISE): that encoder counts backward. Add encoder_reversed=True to that module's line in robot_settings.py, deploy and test it again.
- You rolled the FL wheel and a different module name printed: the drive_can numbers of two modules are swapped. Swap them in robot_settings.py.
- Nothing prints: the movement was too small, or too fast. Turn farther and more slowly, and stop completely for a second.

## The code to look at

```python
angle = module.absoluteDeg()                                      # the Through Bore Encoder, degrees
```

```python
moved = self.steer[name].update(change, now)                      # a whole movement, once it's over
if moved is None or abs(moved) < STEER_DEG:
    return
way = "counterclockwise" if moved > 0 else "CLOCKWISE"            # + = counterclockwise from above
```

```python
if abs(change) > self.tiny:                                       # it moved (more than noise)?
    self.total += change                                          # add it to this movement's total
    self.stillSince = now                                         # and remember when
    return None                                                   # still moving: nothing to report yet
if self.total != 0.0 and now - self.stillSince >= STILL_S:        # moved, then still for a while?
```

- **absoluteDeg()** is the Through Bore Encoder's angle. **wheelMeters()** is how far the drive motor's encoder says the wheel has rolled.
- **angleChange** handles the wrap-around: going from 359 to 1 degree is a change of +2, not -358.
- **MoveWatcher** adds up one movement and reports it once the sensor has been still for 0.3 s, so you get one line per turn of your hand instead of fifty.
- **+ means counterclockwise** seen from above. That's WPILib's rule for all angles.

## Key ideas

- **Name and direction.** If you turn the front left and the console says RR, the encoder plugs are swapped (fix encoder_dio). If it says CLOCKWISE while you turned counterclockwise, that encoder reads backwards (set encoder_reversed=True for that module).
- **Wheel names prove CAN IDs.** Rolling the front left wheel should print FL. If it prints another name, the drive_can numbers are mixed up.
- **Test with the motors off.** Turning things by hand can't break anything, so it's the safest way to check the sensors.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

In robot.py of this step, change STEER_DEG = 5.0 to STEER_DEG = 1.0. Deploy. Turn a module only a little, then gently bump the robot. Predict: what is printed now compared with before?

<details>
<summary>Explain this in detail</summary>

With STEER_DEG = 1.0, even a small nudge of a steering wheel (1 degree or more) is reported. Before, only turns of 5 degrees or more were reported, so little bumps were ignored.

This number is a threshold: the code ignores any movement smaller than it. A threshold separates a real action (you turned the module) from noise (the robot got bumped, or the sensor flickered by a fraction of a degree). Too small and you get lots of false reports; too large and you miss real turns.

</details>

### Exercise 2

Change STILL_S = 0.3 to STILL_S = 2.0. Deploy and turn a module a quarter turn, then stop. How long until the console prints? Why does the delay change?

<details>
<summary>Explain this in detail</summary>

The console now waits about 2 seconds after you stop before it prints. The code (MoveWatcher) adds up one whole movement and reports it only when the sensor has been still for STILL_S seconds. That way a single turn of your hand produces one line instead of fifty.

With 0.3 s the line comes almost immediately after you stop; with 2.0 s the code waits so long that a slow, stop-and-go turn is still counted as one movement. Choosing it is a trade-off between speed of reporting and merging pauses.

</details>

### Exercise 3

Change ROLL_M = 0.01 to ROLL_M = 0.001 and roll a wheel only a few millimeters. Then change it to 0.2 and roll a wheel 10 cm. What do you see each time?

<details>
<summary>Explain this in detail</summary>

With 0.001 (1 mm) even tiny rolls are reported, so the console gets busier and a gentle push on the robot may print lines. With 0.2 (20 cm) the 10 cm roll is too small to count, so nothing prints until you roll the wheel more than 20 cm.

This is the same threshold idea as exercise 1, but for the drive wheel's distance in meters instead of the steering angle in degrees.

</details>

Next: [00_03_steeronebyone](../00_03_steeronebyone/README.md)

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

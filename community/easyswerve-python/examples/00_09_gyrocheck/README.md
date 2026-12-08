# Setup step 9: Check the gyro (IMU)

## What it does

Check the navX gyro, which tells the robot which way it faces. Field-relative driving, turnTo and every path depend on it. This checks the three things that go wrong with gyros: still calibrating, drifting while still, and turns that don't add up.

## Before you start

You need:

- Setup steps 0 to 8 done, or at least steps 0, 1 and 6 (the wheels must drive and steer correctly for the turning test).
- The navX connected and GYRO set to "mxp" or "usb" in robot_settings.py.
- A clear floor space about 2 m by 2 m, where the robot can turn on the spot.
- A charged battery.

Equipment:

- Masking tape
- A tape measure
- A phone stopwatch
- A protractor or the formula in the steps
- A pen and the table below

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\00_09_gyrocheck\robot.py robot.py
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

Part 1: Calibration. 

1. Place the robot on the floor, on a level surface. Turn it on and do not touch or move it.
2. Watch the console. It says the navX is calibrating. Wait until it says calibration finished (about 20 seconds). Write the time it took. Do not touch the robot during this time: moving it makes the gyro measure its own error wrongly, and it will drift for the whole session.

Part 2: Drift (does the heading creep while the robot sits still?).

1. After calibration, leave the robot Disabled and do not touch it. The console prints the heading and the drift in degrees per minute.
2. Time it with a stopwatch. After exactly 1 minute, read the drift and write it down. A good gyro changes less than about 1 degree in a minute.
3. Repeat once more. Write both numbers. Are they about the same?

Part 3: Turning test (does the gyro agree with the real world?).

1. Lay a strip of masking tape on the floor along the robot's side (left side of the robot, parallel to its length), at least 80 cm long, with the robot's side touching or about 3 cm away. This is your reference line.
2. Measure and write down: the gap between the tape and the robot's side at the front of the robot, and the gap at the back. They should be equal if the robot is parallel to the tape.
3. Enable in Autonomous. The robot turns 90 degrees left, then to 180, then to -90 (right), then back to 0. While it runs, watch whether each turn looks like 90 degrees (a quarter turn).
4. When it finishes, measure the front gap and back gap again.
5. Work out the angle error: difference of the two gaps divided by the distance between your two measuring points, then multiplied by 57.3 degrees. For example gaps of 3.0 cm and 4.5 cm over 70 cm: (4.5 - 3.0) / 70 = 0.0214, times 57.3 = about 1.2 degrees.
6. Run it two more times. The error should be about the same each time and within about 2 degrees. Write all three results.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Check | Result |
|---|---|
| Time to calibrate (seconds) | |
| Drift after 1 minute, run 1 (degrees) | |
| Drift after 1 minute, run 2 (degrees) | |

| Turning test run | Front gap start (cm) | Back gap start | Front gap end | Back gap end | Angle error (degrees) |
|---|---|---|---|---|---|
| 1 | | | | | |
| 2 | | | | | |
| 3 | | | | | |

## What you should see

Calibration finishes in under a minute. Drift is under about 1 degree per minute while the robot sits still. After the turning test the robot ends lined up with the tape within about 2 degrees.

If it does not:

- The drift is large (several degrees per minute): the robot was moved during calibration. Power cycle it and keep it still for about 20 seconds.
- The robot turns the wrong way in the turning test (right when it should turn left): the gyro's direction is flipped. Check GYRO in robot_settings.py. Positive angles must be counterclockwise seen from above.
- It ends up consistently off by the same amount each time: a steady error means the gyro or wheel size is off, a random error means slipping. Compare the three runs.
- The navX is not connected: check the MXP connection or USB cable (setup step 1).

## The code to look at

```python
if self.drivetrain.gyroCalibrating():                                 # navX still calibrating?
    self.driftStartTime = None                                        # then don't measure drift yet
```

```python
minutes = (now - self.driftStartTime) / 60.0                          # how long we've measured
drift = heading - self.driftStartHeading                              # how far the heading crept
perMinute = drift / minutes if minutes > 0 else 0.0                   # drift per minute
```

```python
return commands2.SequentialCommandGroup(                              # turn each way, then back to the start:
    commands2.PrintCommand("Turning test: mark where it faces now"),
    self.drivetrain.turnTo(90),                                       # face left
    self.drivetrain.turnTo(180),                                      # face backwards
    self.drivetrain.turnTo(-90),                                      # face right
    self.drivetrain.turnTo(0),                                        # back to the start
    commands2.PrintCommand("Turning test done: facing the mark?"),    # if the gyro is right
)
```

- **gyroCalibrating()** is True for the first several seconds after power-on, while the navX measures its own error. The robot must sit still the whole time.
- **Drift** is how much the heading changes while the robot isn't moving. The code remembers the heading when calibrating ends, then divides the change by the time: degrees per minute.
- **disabledInit** runs once each time the robot is disabled, so every disable starts a fresh drift test.
- **The turning test** turns to four directions and back to 0. If the gyro is right, the robot ends facing exactly where it started.

## Key ideas

- **The navX calibrates itself** at power-on, measuring its tiny built-in error so it can subtract it. If the robot moves during that, the error is measured wrong and the heading drifts for the whole match. That's why teams keep the robot still for about 20 seconds after turning it on.
- **A rate, not a number.** Drift is measured in degrees per minute, because a small error grows over time. A good gyro barely changes while still.
- **Testing against the real world.** The code can't tell if it's wrong about where it faces. A tape mark on the floor can.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

In makeAuto change one of the turns: replace self.drivetrain.turnTo(180) with self.drivetrain.turnTo(135). Predict where the robot faces at that step. Run it and measure the angle with the tape and gap method (or a protractor).

<details>
<summary>Explain this in detail</summary>

turnTo takes an absolute heading, 0 at the robot's starting direction, positive counterclockwise. 135 degrees is a diagonal toward the back-left. The robot should end that move rotated 135 degrees counterclockwise from where it started, which is 45 degrees short of facing fully backward.

The robot then continues to -90 and 0, so the final result should still be facing the tape. If it is not, your gyro or turning gains have an error that adds up over four turns.

</details>

### Exercise 2

Find minutes = (now - self.driftStartTime) / 60.0. Change 60.0 to 1.0, deploy, and read the drift number. Why does the number change, and which one is correct?

<details>
<summary>Explain this in detail</summary>

The code divides the total drift by minutes. With 1.0 instead of 60.0, "minutes" is really in seconds (it is 60 times larger than the real number of minutes), so the drift per minute shown becomes 60 times smaller than the truth. The change was wrong: the original 60.0 correctly converts seconds to minutes.

Why a rate? A tiny error that looks harmless in one second adds up to a lot in a three-minute match. Expressing drift per minute lets you compare the gyro with the length of a real match.

</details>

### Exercise 3

Add a fifth turn at the end of the sequence: self.drivetrain.turnTo(45) before the final turnTo(0). Run it and check the robot still ends at the tape. What would you expect if the gyro had an error that grows with each turn?

<details>
<summary>Explain this in detail</summary>

The sequence 90, 180, -90, 45, 0 should still end facing the starting direction because each turnTo is an absolute heading, not a relative one: the robot always turns to the same compass-like direction no matter how it got there. A gyro error does not add up the way it would if each turn were "turn another 90".

If the final angle were off, you would know the gyro itself is off, since an absolute heading depends only on what the gyro reports.

</details>

Next: [00_10_wheeldiameter](../00_10_wheeldiameter/README.md)

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

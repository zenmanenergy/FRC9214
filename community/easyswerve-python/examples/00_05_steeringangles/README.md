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
4. Press D-pad left. All four wheels turn to 90 degrees (pointing left, sideways). Look from above: are all four parallel to each other, and perpendicular to the front-to-back direction of the robot? Hold the straight edge across the front of the robot's frame and check each wheel's tread sits square to it.
5. Press D-pad right (-90 degrees) and D-pad down (180 degrees, pointing backward). Check them the same way.
6. Watch the console after each press. It lists each wheel's final error in degrees and how long it took to settle. Write them down. Settling means it got within 2 degrees and stayed there.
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
- A wheel jitters back and forth around the target: it may be a real overshoot, or the NEO's built-in sensor resolution (about 0.4 degrees per count) is showing.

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

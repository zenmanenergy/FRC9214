# Setup step 10: Measure the wheel diameter

## What it does

Make the robot's distances match the real world. The drive encoders count wheel turns; the code turns that into meters using WHEEL_DIAMETER_M in robot_settings.py. Treads wear down, so the real diameter shrinks and every distance (and every PathPlanner path) comes out wrong. This drives a test distance, you measure how far it really went, and the robot calculates the right diameter.

## Before you start

You need:

- Setup steps 0 to 8 done, so the robot drives straight and the steering and drive are tuned. Step 9 (gyro) is also recommended.
- The practice carpet marked out and its size in robot_settings.py, or a large clear floor.
- A charged battery, and wheels with clean, dry tread (dirt or dust makes slipping that hides the real size).

Equipment:

- A tape measure with millimeters (a 5 m tape is best)
- Masking tape
- Calipers (a vernier or digital caliper) if you have them
- A pen and the tables below

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\00_10_wheeldiameter\robot.py robot.py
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

Part 1: Measure the wheel directly first (so you know roughly what to expect).

1. With the robot on blocks, use the calipers to measure the diameter of each wheel across the tread, at the widest point, in millimeters. Measure at three different places around the wheel and average them. If you do not have calipers, wrap a strip of paper around the tread, mark where it overlaps, and measure the length with a ruler: that is the circumference; divide by 3.1416.
2. Write each wheel's diameter. New EasySwerve wheels are 101.6 mm (0.1016 m). Worn wheels are smaller.
3. Compare with WHEEL_DIAMETER_M in robot_settings.py (it is in meters: 101.6 mm is 0.1016).

Part 2: The driving test (this is the measurement that sets the number).

1. Put the robot at one end of the carpet, facing the long way, centered side to side, with the back bumper about 20 cm from the edge.
2. Put a tape mark on the floor exactly at the center of the front bumper's front edge. Make the tape mark thin and sharp, like a short line across the bumper's edge, so you can measure to it precisely.
3. Enable in Autonomous. The robot drives slowly (speed 0.15) for 2 m (less if the carpet is shorter) and stops. Wait for it to stop completely.
4. The console says how far the encoders think it drove, and how many centimeters off from the distance asked. Write down the encoder distance.
5. Disable. Now measure with the tape measure: from your tape mark on the floor to the same point on the front bumper's front edge. Keep the tape straight and read to the nearest millimeter. Do it twice and average. Write it down in meters (for example 1.962).
6. Open the dashboard (Elastic, connected to the robot). Find the box "Wheel Check/Measured distance (m)", type your measured distance, and press Enter. While disabled, the console prints the suggested WHEEL_DIAMETER_M.
7. Write the suggested number in the table. Type it into robot_settings.py (WHEEL_DIAMETER_M = 0.0xxx), save, and deploy.
8. Verify: run the test again from the same starting position and measure again. The measured distance should now be within about 1 cm of the target (or of the encoder distance).
9. Repeat the whole thing a third time, at the same speed, to see how repeatable it is. If the three runs differ by more than 1 cm, the wheels may be slipping or the tape measure may have moved.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Wheel | Diameter by calipers (mm) | Average of 3 spots |
|---|---|---|
| FL | | |
| FR | | |
| RL | | |
| RR | | |

| Run | Distance asked (m) | Encoders said (m) | I measured (m) | Suggested WHEEL_DIAMETER_M |
|---|---|---|---|---|
| 1 (before change) | | | | |
| 2 (after change) | | | | |
| 3 (repeat) | | | | |

## What you should see

The suggested WHEEL_DIAMETER_M is close to the diameter you measured with calipers (within about 1 mm, or 0.001 m). After you change robot_settings.py and run again, the robot stops within about 1 cm of the target by the tape measure.

If it does not:

- The suggested value is very different from the calipers (more than 3 mm): the wheels slipped during the test, or you measured from a different point on the bumper. Slow down, clean the tread, and measure again.
- The result changes a lot between runs: slipping. Run it at speed 0.15 as written, or on a floor with more grip.
- The dashboard box does nothing: Elastic must be connected to the robot, and the box name must match exactly: Wheel Check/Measured distance (m).

## The code to look at

```python
pairs = zip(self.startDistances, end)                              # (start, end) for each wheel
rolled = [abs(e - s) for s, e in pairs]                            # how far each wheel rolled
self.encoderDistance = sum(rolled) / len(rolled)                   # the average of the 4
```

```python
ratio = measured / self.encoderDistance                            # real distance / encoder distance
correct = robot_settings.WHEEL_DIAMETER_M * ratio                  # the real diameter: same ratio
```

- **wheelDistances()** gives how far each wheel has rolled, by its encoder. The difference between the start and the end, averaged over the 4 wheels, is the encoder distance.
- **The correction is one ratio.** The robot thinks it drove encoderDistance; it really drove measured. The diameter is wrong by the same ratio, so correct diameter = current diameter x measured / encoder distance.
- **speed=0.15** is slow on purpose: if the wheels slip, the encoders count turns that didn't move the robot, and the calibration would be wrong.
- **getNumber** reads a value typed into the dashboard. putNumber in robotInit creates the box.

## Key ideas

- **Why it's a ratio:** each wheel turn rolls pi x diameter. Distance = turns x pi x diameter. The turns are the same in both, so distance and diameter change in the same proportion.
- **Calibrating against a trusted measurement.** A tape measure is the reference; the code is adjusted to agree with it. This is how most sensors are calibrated.
- **One number fixes everything.** Change WHEEL_DIAMETER_M, redeploy, and driving, autos and paths are all corrected.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Work it out by hand first. The robot thinks it drove 1.50 m, but you measure 1.46 m. The current WHEEL_DIAMETER_M is 0.1016. What is the new diameter? Then check it with the code's formula: correct = WHEEL_DIAMETER_M x measured / encoderDistance.

<details>
<summary>Explain this in detail</summary>

New diameter = 0.1016 x 1.46 / 1.50 = 0.0989 m (98.9 mm). The robot rolled less far than the encoders thought, so the wheels are smaller than the setting says.

Why a ratio? Each wheel turn rolls pi x diameter. Distance = turns x pi x diameter. The turns are the same in both the real world and the code's calculation, so distance and diameter are in the same proportion. That is why the correction is just one multiplication.

</details>

### Exercise 2

In makeAuto change speed=0.15 to speed=0.5 and run the test again on the same carpet. Does the suggested diameter change? Predict first, then explain any difference.

<details>
<summary>Explain this in detail</summary>

At higher speed the wheels are more likely to slip as the robot speeds up and slows down, so the encoders count wheel turns that did not move the robot. The suggested diameter is then too small (the robot seems to have traveled less than the encoders say). The slow speed 0.15 is chosen on purpose so slipping is minimal.

This shows that a calibration is only as good as the conditions it is measured in. Calibrate gently, then trust the number at other speeds.

</details>

### Exercise 3

Find TEST_DISTANCE_M = carpet.fitMeters(2.0, carpet.END_AHEAD_M) and change 2.0 to 1.0. Run the test and compare how accurate the measured diameter is. Is a longer or shorter test better, and why?

<details>
<summary>Explain this in detail</summary>

A longer test is better. A tape measure error of 2 mm is 0.2 percent of 1 m but only 0.1 percent of 2 m, so the same reading error causes a smaller error in the ratio over a longer drive. The same goes for any small stopping error at the end.

This is a general rule in measurement: make the thing you are measuring as large as is practical, so the fixed errors become small compared with it.

</details>

Next: [00_11_autotuneposition](../00_11_autotuneposition/README.md)

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

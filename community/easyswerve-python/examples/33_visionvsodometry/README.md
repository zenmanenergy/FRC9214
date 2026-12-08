# 33: Wheels only vs. wheels + cameras

## What it does

See why cameras help. The robot tracks its position two ways at once: wheels only (encoders and gyro, called odometry) and wheels + cameras (the drivetrain's real position, corrected whenever a camera sees a tag). Every 2 seconds while it drives, it prints both on one line with how far apart they are, and once more when it's disabled. With slipping wheels, the wheels-only position drifts and the cameras pull the real one back.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A robot with the setup steps done, especially steps 9 and 10 (gyro and wheel size). Vision adds to those; it does not replace them.
- The Orange Pi with PhotonVision running, with the cameras plugged in, named in the PhotonVision web page exactly the same as in CAMERAS in robot_settings.py (default names: front and back), and the Pi on the robot's network. docs/VISION.md walks through this.
- In robot_settings.py: VISION_ENABLED = True. In pyproject.toml: remove the # in front of photonlibpy. Then run once in the VS Code terminal (needs internet): py -m robotpy sync. The photonlibpy version must match the PhotonVision version on the Pi.
- A printed AprilTag of the family and size your PhotonVision pipeline is set to (the official game size), taped flat to a board or wall. Tag numbers are printed under the tag.
- The cameras measured: forward_m, left_m, up_m, yaw_deg and tilt_up_deg typed into CAMERAS in robot_settings.py from a tape measure, and measured=True (docs/VISION.md explains how). Without this the cameras are watch-only and the two positions will be almost the same.

Equipment:

- A tape measure with millimeters
- Masking tape
- A printed AprilTag on a board
- A pen and the table below

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\33_visionvsodometry\robot.py robot.py
```

   This replaces your robot.py with this example's. Your robot_settings.py is not touched. To put the starting robot back later, run copy examples\01_basic\robot.py robot.py.
4. Turn the robot on and wait about one minute. Connect the laptop to the robot's Wi-Fi (its name starts with your team number), or plug a USB cable from the laptop into the roboRIO.
5. Open the Driver Station. The Communications light and the Robot Code light should be green. The Joysticks light should also be green (see the Driver Station tips at the end of setup step 0).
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

1. Tape the tag flat to a wall or a rigid board at the same height as the field's tag (the center of the tag at the height given by the field map; ask your coach for it), so the camera sees it near the middle of its picture.
2. Put the robot about 2 m in front of the tag, facing it, with 2 m clear behind it. Put a tape mark at the center of the robot (the start mark) and another strip along its front edge.
3. Restart the robot code. The first print shows both positions starting together.
4. Enable in Autonomous. It drives back and forth for 12 seconds. Every 2 seconds the console prints one line with the wheels-only position, the wheels+cameras position, and how far apart they are.
5. When it stops (disable if it has not), the console prints a Final: line. Write down all lines.
6. Now measure the truth with the tape measure: how far is the center of the robot from the start mark? (The robot goes back and forth, so it ends near the start.)
7. Compute: the wheels-only position changed by how much from the start (its x and y at the end minus at the beginning)? And the wheels+cameras position? Which is closer to your tape measurement?
8. To see the cameras help, repeat with a slippery surface or push the robot sideways by hand during the run: the wheels-only number drifts, and the cameras pull the other number back.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Run | Wheels-only end (x, y) | Wheels+cameras end (x, y) | How far apart (m) | Real distance from the start mark (m) |
|---|---|---|---|---|
| 1 | | | | |
| 2 (with a push) | | | | |

## What you should see

After a gentle run the two positions are close (within a few centimeters). After a push or slip, the wheels-only position is wrong by about how far you pushed, and the wheels+cameras position stays close to the truth.

If it does not:

- The console says vision is off: VISION_ENABLED is False, or the deploy did not include photonlibpy (run py -m robotpy sync and deploy again).
- A camera never shows connected: the name in robot_settings.py does not match PhotonVision's exactly (capital letters matter), or the Pi is not on the robot network, or the photonlibpy and PhotonVision versions do not match.
- The two positions never differ: the cameras are not measured (measured=False), so they are watch-only. Measure them and set measured=True.

## The code to look at

```python
self.wheelsOnly = SwerveDrive4Odometry(                       # our own wheels-only tracker (no cameras):
    self.drivetrain.kinematics,                               # the robot's shape (where the wheels are)
    self.drivetrain.gyroRotation(),                           # which way it faces
    self.drivetrain.modulePositions(),                        # how far each wheel rolled, which way
)
```

```python
heading = self.drivetrain.gyroRotation()                      # the gyro, now
wheels = self.drivetrain.modulePositions()                    # the wheels, now
self.wheelsOnly.update(heading, wheels)                       # update the wheels-only tracker every loop
```

```python
self.wheelsOnly.resetPosition(                                # start it from:
    self.drivetrain.gyroRotation(),                           # the gyro now
    self.drivetrain.modulePositions(),                        # the wheels now
    self.drivetrain.getPose(),                                # and the drivetrain's position
)
```

- **SwerveDrive4Odometry** is WPILib's wheels-only position tracker. It needs the robot's shape (kinematics), the gyro heading, and how far each wheel has rolled in which direction (module positions).
- **update** must run every loop (robotPeriodic) with fresh readings, or the tracker falls behind.
- **resetPosition** puts both trackers at the same starting spot, so any difference later comes from the cameras.
- **getPose()** on the drivetrain is the fused position: the same wheel tracking, plus camera corrections.

## Key ideas

- **Odometry adds up small errors.** Each loop adds a tiny move; slips and bumps add tiny mistakes that never go away, so the error grows the longer you drive.
- **Cameras don't drift, but they're noisy and not always there.** Sensor fusion (a pose estimator) mixes them: wheels for smooth fast updates, cameras to pull the error back.
- **Trust depends on distance.** Close tags with several in view count a lot; one far tag counts a little.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change withTimeout(12.0) to withTimeout(30.0). Does the gap between the two positions grow? Predict first.

<details>
<summary>Explain this in detail</summary>

Usually the wheels-only position slowly drifts further from the truth (small wheel slips and gyro errors add up), while the camera-corrected one stays near the truth because each camera sighting corrects it. A longer run shows the difference more clearly. This is why cameras matter more on a long match than a short test.

</details>

### Exercise 2

Change forward=-0.3 and forward=0.3 in backAndForth to -0.6 and 0.6, with 1.0 s legs (make sure the floor is long enough). Does the gap change?

<details>
<summary>Explain this in detail</summary>

Higher speed makes the wheels slip more on acceleration, and the camera image can blur, so the drift usually grows but the cameras may also reject blurred pictures. Compare the printed gap. Speed hurts both kinds of tracking, in different ways.

</details>

### Exercise 3

Change if now - self.lastPrint < 2.0 to < 0.5. What do you see on the console, and is it easier or harder to learn from?

<details>
<summary>Explain this in detail</summary>

Four times as many lines, so the changes are visible in finer detail but the console fills up. Printing every half second is good for a short test; every 2 seconds is better for a long one.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

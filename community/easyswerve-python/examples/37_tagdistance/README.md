# 37: How far away is the tag?

## What it does

Print each camera's view of a tag (its number, yaw, pitch) and the distance to it worked out from the pitch, the camera's height and tilt. You compare the printed distance with a tape measure, which shows how good the camera numbers in robot_settings.py are.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A robot with the setup steps done, especially steps 9 and 10 (gyro and wheel size). Vision adds to those; it does not replace them.
- The Orange Pi with PhotonVision running, with the cameras plugged in, named in the PhotonVision web page exactly the same as in CAMERAS in robot_settings.py (default names: front and back), and the Pi on the robot's network. docs/VISION.md walks through this.
- In robot_settings.py: VISION_ENABLED = True. In pyproject.toml: remove the # in front of photonlibpy. Then run once in the VS Code terminal (needs internet): py -m robotpy sync. The photonlibpy version must match the PhotonVision version on the Pi.
- A printed AprilTag of the family and size your PhotonVision pipeline is set to (the official game size), taped flat to a board or wall. Tag numbers are printed under the tag.
- The front camera's height (up_m) and tilt (tilt_up_deg) measured and typed into CAMERAS in robot_settings.py. This example shows whether you measured them well.

Equipment:

- A tape measure with millimeters
- Masking tape
- A printed AprilTag on a board
- A pen and the table below
- A phone with a level or angle app (to measure the tilt)
- A piece of string or a second tape measure

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\37_tagdistance\robot.py robot.py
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

Part 1: Measure the camera (do this carefully: the distance depends on it).

1. Measure the height of the camera lens above the floor, in meters, with the tape measure (up_m). Write it down and check it matches robot_settings.py.
2. Measure the tilt: put the phone's angle app flat against the camera's face (or against a flat edge of the camera case that points the same way as the lens) and read the angle above level in degrees (tilt_up_deg). Check it matches robot_settings.py.
3. If either is wrong, fix robot_settings.py (leave measured=False if you have not done the full measurement in docs/VISION.md), deploy, and continue.

Part 2: Measure the distances.

1. Tape the tag flat to a wall or a rigid board at the same height as the field's tag (the center of the tag at the height given by the field map; ask your coach for it), so the camera sees it near the middle of its picture. The center of the tag must be at the height of the field map's tag (the code uses the map's height for the calculation). Measure the center's height and write it down: if it differs from the map's, your distances will be off by a predictable amount.
2. Put the robot facing the tag. Mark the floor with tape at 1.0 m, 1.5 m, 2.0 m, 2.5 m and 3.0 m from the wall, measured along the floor from the wall under the tag to the camera's lens (not the robot's bumper).
3. Place the robot with the camera lens exactly over each mark in turn. For each, read the printed distance in the console (it prints twice a second; wait for a steady number) and write it down.
4. Compute the error for each: printed minus tape distance, and as a percentage of the tape distance.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Tape distance (m) | Printed distance (m) | Error (m) | Error (percent) |
|---|---|---|---|
| 1.0 | | | |
| 1.5 | | | |
| 2.0 | | | |
| 2.5 | | | |
| 3.0 | | | |

## What you should see

The printed distance is within about 5 to 10 percent of the tape distance. The error grows with distance, because at long range one degree of pitch covers more floor.

If it does not:

- The console says vision is off: VISION_ENABLED is False, or the deploy did not include photonlibpy (run py -m robotpy sync and deploy again).
- A camera never shows connected: the name in robot_settings.py does not match PhotonVision's exactly (capital letters matter), or the Pi is not on the robot network, or the photonlibpy and PhotonVision versions do not match.
- Every printed distance is about the same percentage too big or too small: the tilt or height is wrong in robot_settings.py. Re-measure them.
- The distance prints ? : the tag appears nearly level with the camera (the angle is too small), so the math cannot work. Raise or lower the tag, or tilt the camera.

## The code to look at

```python
rise = tagPose.Z() - cam.up_m                                # how much higher the tag is than the lens
angle = math.radians(cam.tilt_up_deg + tag.getPitch())       # how far above level the camera sees it
return rise / math.tan(angle)                                # distance along the floor (m)
```

## Key ideas

- **Pitch is an angle, distance is trigonometry.** The camera sees the tag some angle above level. A right triangle has the height difference on one side and the floor distance on the other, so distance = height / tan(angle).
- **It only works if the numbers are true.** up_m and tilt_up_deg in robot_settings.py must be what you measured. A wrong tilt makes every distance wrong by a lot.
- **The tag's height comes from the field map.** vision.layout knows every tag's position in 3D.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change the tilt in robot_settings.py: CAMERAS front tilt_up_deg from your measured value to 10 degrees more. Predict whether the printed distances get bigger or smaller, then check one distance.

<details>
<summary>Explain this in detail</summary>

The distances get smaller, because the code thinks the camera is tilted up more, so the tag looks higher above the line of sight than it really is: a larger angle gives a smaller distance (distance = height / tan(angle)). It proves how much the answer depends on measuring the tilt correctly. Put the true value back.

</details>

### Exercise 2

Change print rate: if now - self.lastPrint < 0.5 to 0.1. Is the distance steady when the robot does not move? Estimate the noise (how much the last digit changes).

<details>
<summary>Explain this in detail</summary>

At 10 prints per second you see small jitter in the last digit, from camera noise and pixel rounding, usually a centimeter or two at 1 to 2 m and more at 3 m. A good measurement comes from a steady number, so wait for it. Averaging several readings would reduce the noise.

</details>

### Exercise 3

Change the print line to also show the yaw in a text way: add f"{'LEFT' if tag.getYaw() < 0 else 'RIGHT'}" to the end of the print. Which side of the picture is the tag on when yaw is positive?

<details>
<summary>Explain this in detail</summary>

Positive yaw means the tag is to the right of the camera's center, so the word printed is RIGHT. In the PhotonVision convention used by this code, yaw + is right of center, which is why the aim example turns negative (clockwise) to follow a positive yaw. Checking what a sign means by printing a word is a good habit.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

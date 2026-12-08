# 34: Aim at an AprilTag

## What it does

Point the robot straight at an AprilTag. Hold A and the robot turns until the tag is in the middle of the front camera's picture, while the left stick still drives. This uses the camera's picture directly, not the field map, so it works even before the cameras are measured. Good for aiming a shooter.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- The Orange Pi with PhotonVision running, with the cameras plugged in, named in the PhotonVision web page exactly the same as in CAMERAS in robot_settings.py (default names: front and back), and the Pi on the robot's network. docs/VISION.md walks through this.
- In robot_settings.py: VISION_ENABLED = True. In pyproject.toml: remove the # in front of photonlibpy. Then run once in the VS Code terminal (needs internet): py -m robotpy sync. The photonlibpy version must match the PhotonVision version on the Pi.
- A printed AprilTag of the family and size your PhotonVision pipeline is set to (the official game size), taped flat to a board or wall. Tag numbers are printed under the tag.
- An Xbox controller in slot 0. The cameras do not need to be measured for this example: it uses only what the camera sees.

Equipment:

- A tape measure with millimeters
- Masking tape
- A printed AprilTag on a board
- A pen and the table below
- A protractor or the gap method (setup step 9)

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\34_aimattag\robot.py robot.py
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
2. Put the robot about 2.5 m from the tag, turned about 30 degrees away from it, so the tag is still in the front camera's view but off to one side. Make a tape mark along the robot's front edge.
3. Enable in Autonomous. The robot turns in place for 4 seconds to center the tag, then prints "Aimed: is the tag centered?".
4. Disable. Check: is the tag in the middle of the front camera's picture? Look at the picture in the PhotonVision web page (camera view on the Pi) and read the yaw: it should be near 0. Or hold a straight edge along the robot's front-to-back line, and see whether it points at the tag. Write the yaw you read in PhotonVision.
5. Enable in Teleoperated and hold A while pushing the left stick: the robot drives where you say but keeps turning to face the tag. Release A: it stops aiming.
6. Test with two tags in view: it aims at the camera's best tag. Write which one.
7. Repeat the Autonomous test from other starting angles: 60 degrees away, then on the other side. Record the final yaw each time.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Start angle away from the tag (degrees, approximate) | Final yaw in PhotonVision (degrees) | Centered within 2 degrees? |
|---|---|---|
| 30 left | | |
| 30 right | | |
| 60 | | |

## What you should see

The robot turns toward the tag and stops with the tag nearly in the middle of the front camera's picture (yaw within about 2 degrees).

If it does not:

- The console says vision is off: VISION_ENABLED is False, or the deploy did not include photonlibpy (run py -m robotpy sync and deploy again).
- A camera never shows connected: the name in robot_settings.py does not match PhotonVision's exactly (capital letters matter), or the Pi is not on the robot network, or the photonlibpy and PhotonVision versions do not match.
- The robot turns away from the tag and runs off: the sign of the aim is wrong, usually because the camera is mounted upside down or yaw_deg is wrong. Disable at once and check CAMERAS.

## The code to look at

```python
tag = self.vision.target(CAMERA)                                 # what the camera sees now (None = no tag)
if tag is None:
    return 0.0                                                   # no tag in sight: don't turn
```

```python
turn = -tag.getYaw() * AIM_GAIN                                  # yaw + = tag right of center, so turn right (-)
return max(-0.3, min(0.3, turn))                                 # limit to 30 % turning speed
```

```python
turn = self.aimTurnSpeed()                                       # the camera does the turning
self.drivetrain.drive(forward, left, turn, True)                 # True = field-relative
```

- **vision.target("front")** is what the front camera sees right now: the best tag, or None. Pass a tag number, like target("front", 7), to aim at one tag only.
- **getYaw()** is how many degrees the tag is right (+) or left (-) of the picture's center.
- **The minus sign:** tag to the right means turn right, and turning right (clockwise) is negative in WPILib.
- **AIM_GAIN** is a P controller: turn faster when far off, slower as it gets centered. The limit keeps it from spinning too fast.

## Key ideas

- **Feedback.** The camera sees the result of each turn, so the robot keeps correcting until it's centered. This is the same idea as PID, with the camera as the sensor.
- **Always handle None.** Tags go out of view all the time. The code stops turning instead of crashing.
- **Picture vs. map.** Aiming with yaw only needs the picture. Driving to a spot (example 38) needs the robot's position on the field.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change AIM_GAIN = 0.01 to 0.003, then to 0.03. For each, predict how the aiming behaves, then run Autonomous and note how long it takes to center and whether it overshoots.

<details>
<summary>Explain this in detail</summary>

With 0.003 the robot turns slowly and may not center within 4 seconds. With 0.03 it turns quickly, may overshoot and swing back and forth around the tag. AIM_GAIN is a P gain: turn speed is proportional to how far off center the tag is. A bigger gain reacts faster but can oscillate. It is the same idea as the steering tuning in setup step 7.

</details>

### Exercise 2

Change the line turn = -tag.getYaw() * AIM_GAIN to turn = tag.getYaw() * AIM_GAIN (remove the minus). Predict what happens, and be ready on the Disable key.

<details>
<summary>Explain this in detail</summary>

The robot turns AWAY from the tag, faster and faster as the tag moves farther off center, until the tag leaves the picture and it stops. The sign matters: a positive yaw means the tag is to the right, so the robot must turn right (negative turn). A wrong sign makes a feedback loop run away instead of settling.

</details>

### Exercise 3

Change max(-0.3, min(0.3, turn)) to max(-0.1, min(0.1, turn)). Predict the difference and test with a tag far off to the side.

<details>
<summary>Explain this in detail</summary>

The robot never turns faster than 10 percent speed, so it takes a lot longer to reach a tag that is far off center, but it is very gentle near the end. The limit is a safety cap: the gain times a large error could otherwise ask for a violent spin.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

# 40: Rumble when the tag is centered

## What it does

The controller rumbles while the front camera sees a tag nearly in the middle of its picture. A driver lining up by hand can feel when to stop turning.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- The Orange Pi with PhotonVision running, with the cameras plugged in, named in the PhotonVision web page exactly the same as in CAMERAS in robot_settings.py (default names: front and back), and the Pi on the robot's network. docs/VISION.md walks through this.
- In robot_settings.py: VISION_ENABLED = True. In pyproject.toml: remove the # in front of photonlibpy. Then run once in the VS Code terminal (needs internet): py -m robotpy sync. The photonlibpy version must match the PhotonVision version on the Pi.
- A printed AprilTag of the family and size your PhotonVision pipeline is set to (the official game size), taped flat to a board or wall. Tag numbers are printed under the tag.
- An Xbox controller with rumble in slot 0.

Equipment:

- A tape measure with millimeters
- Masking tape
- A printed AprilTag on a board
- A pen and the table below
- A protractor (optional)

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\40_tagrumble\robot.py robot.py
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
2. Enable in Teleoperated (or leave it disabled: the rumble works in every mode).
3. Hold the controller. Put the robot facing the tag from about 2 m. Turn the robot slowly by hand (disabled) or with the right stick (enabled). The controller should rumble only when the tag is near the middle of the front camera's picture.
4. Find the range: turn the robot slowly past the tag from left to right. Mark on the floor (tape on the floor along the robot's side, at the start and end of the rumble) where the rumble starts and stops. Measure the angle between those two marks with the gap method or a protractor. Write it down.
5. Compare with CENTERED_DEG: the full width of the rumble zone should be about twice that number (plus and minus).
6. Hide the tag: the rumble stops. Write what you felt.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Test | Result |
|---|---|
| Rumble starts at (degrees from center) | |
| Rumble stops at (degrees from center) | |
| Width of the rumble zone (degrees) | |
| CENTERED_DEG x 2 | |

## What you should see

The controller buzzes only while the tag is within about plus or minus 3 degrees of the camera's center, and stops when the tag leaves that zone or disappears.

If it does not:

- The console says vision is off: VISION_ENABLED is False, or the deploy did not include photonlibpy (run py -m robotpy sync and deploy again).
- A camera never shows connected: the name in robot_settings.py does not match PhotonVision's exactly (capital letters matter), or the Pi is not on the robot network, or the photonlibpy and PhotonVision versions do not match.
- No rumble even when centered: the controller may not support rumble, or the camera name is wrong.

## The code to look at

```python
centered = tag is not None and abs(tag.getYaw()) < CENTERED_DEG  # a tag, close to the middle?
amount = 0.5 if centered else 0.0                            # half rumble when centered, else off
self.controller.setRumble(self.rumbleKind, amount)           # set how hard it shakes
```

## Key ideas

- **Feedback for people.** Vision results do not have to move the robot: they can tell the driver something.
- **True or False in one line.** centered is a yes/no value made from two checks joined by and.
- **A threshold.** CENTERED_DEG defines how close is close enough.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change CENTERED_DEG = 3.0 to 10.0. Predict how the rumble zone changes and measure it.

<details>
<summary>Explain this in detail</summary>

The zone becomes about three times wider (plus and minus 10 degrees). A larger threshold is more forgiving, a smaller one is more precise, but a small zone can flicker as the tag jitters at the edge.

</details>

### Exercise 2

Change 0.5 to 1.0 in amount = 0.5 if centered else 0.0, and add a second level: amount = 1.0 if centered else (0.2 if tag is not None else 0.0). Describe the three states you feel.

<details>
<summary>Explain this in detail</summary>

Full rumble means the tag is centered, a faint rumble means a tag is visible but off center, and none means no tag at all. The driver gets three kinds of information through one motor, just by changing its strength.

</details>

### Exercise 3

Change CAMERA = "front" to CAMERA = "back". Which side of the robot do you now point at the tag to feel the rumble?

<details>
<summary>Explain this in detail</summary>

The back of the robot. The code reads whichever camera you name, so the camera that sees the tag decides. Use the name that is in robot_settings.py (and in PhotonVision exactly).

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

# 42: Aim with the front or the back camera

## What it does

Hold A to aim the robot's front camera at a tag, or hold B to aim the back camera at a tag. One function does both: you tell it which camera to use.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- The Orange Pi with PhotonVision running, with the cameras plugged in, named in the PhotonVision web page exactly the same as in CAMERAS in robot_settings.py (default names: front and back), and the Pi on the robot's network. docs/VISION.md walks through this.
- In robot_settings.py: VISION_ENABLED = True. In pyproject.toml: remove the # in front of photonlibpy. Then run once in the VS Code terminal (needs internet): py -m robotpy sync. The photonlibpy version must match the PhotonVision version on the Pi.
- A printed AprilTag of the family and size your PhotonVision pipeline is set to (the official game size), taped flat to a board or wall. Tag numbers are printed under the tag.
- Two cameras (front and back) both working. An Xbox controller in slot 0.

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
copy examples\42_choosecamera\robot.py robot.py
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
2. Put the robot about 2.5 m from the tag, turned about 30 degrees away so the tag is in the FRONT camera's view but off to the side.
3. Enable in Teleoperated and hold A. The robot turns so the front faces the tag. Release.
4. Turn the robot around so the BACK of the robot is toward the tag, about 30 degrees off, and the tag is in the back camera's view. Hold B. The robot turns so its back faces the tag.
5. Check each result with the straight-edge method: put a straight edge along the robot's front-to-back line and see that it points at the tag (or points away from it for the back camera). Write which end points at the tag.
6. Try the wrong camera: hold B with the tag in front of the front camera only. The robot should not move (the back camera sees nothing). Write what happened.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Test | Which end faced the tag? | Final yaw (degrees) |
|---|---|---|
| Hold A, tag in front camera | | |
| Hold B, tag in back camera | | |
| Hold B, tag only in front camera | | |

## What you should see

A turns the front toward the tag, B turns the back toward it, and the wrong camera does nothing.

If it does not:

- The console says vision is off: VISION_ENABLED is False, or the deploy did not include photonlibpy (run py -m robotpy sync and deploy again).
- A camera never shows connected: the name in robot_settings.py does not match PhotonVision's exactly (capital letters matter), or the Pi is not on the robot network, or the photonlibpy and PhotonVision versions do not match.

## The code to look at

```python
front = commands2.RunCommand(lambda: self.aimWith("front"), self.drivetrain)
back = commands2.RunCommand(lambda: self.aimWith("back"), self.drivetrain)
```

## Key ideas

- **A function with a parameter.** aimWith takes the camera name, so the same code serves both cameras.
- **lambda wraps a call.** A RunCommand wants a function with no arguments. lambda: self.aimWith("front") is a tiny function that calls aimWith with the argument filled in.
- **The back camera aims the back.** Centering a tag in the back camera turns the robot so its back faces the tag.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change the B button to X: self.controller.b().whileTrue(back) to self.controller.x().whileTrue(back). Which button aims the back camera now?

<details>
<summary>Explain this in detail</summary>

X. Buttons and commands are connected only by the binding line, so you can rearrange them freely. Put aim buttons where the driver's thumb already is.

</details>

### Exercise 2

Add a third camera choice using the same function: add side = commands2.RunCommand(lambda: self.aimWith("left"), self.drivetrain) and bind it to the Y button. What happens if you do not have a camera named left?

<details>
<summary>Explain this in detail</summary>

Nothing: the target function returns None for an unknown camera, so aimTurn gives 0 and the robot does not turn. No error appears. That is polite but can be confusing, so a print of a warning when the name is wrong would help.

</details>

### Exercise 3

Change AIM_GAIN = 0.01 to 0.02 and aim with the back camera. Does the aim behave the same as with the front camera?

<details>
<summary>Explain this in detail</summary>

Yes, the behavior is the same: it turns faster and may overshoot a bit more. The aim rule (turn opposite to the yaw) works the same for any camera because it only depends on where the tag is in that camera's picture.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

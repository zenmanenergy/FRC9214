# 45: Search, aim, then drive to the tag

## What it does

An auto in four steps: spin slowly until the front camera sees a tag, aim at it, then drive to a spot 1 m in front of it using the field map.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A robot with the setup steps done, especially steps 9 and 10 (gyro and wheel size). Vision adds to those; it does not replace them.
- The Orange Pi with PhotonVision running, with the cameras plugged in, named in the PhotonVision web page exactly the same as in CAMERAS in robot_settings.py (default names: front and back), and the Pi on the robot's network. docs/VISION.md walks through this.
- In robot_settings.py: VISION_ENABLED = True. In pyproject.toml: remove the # in front of photonlibpy. Then run once in the VS Code terminal (needs internet): py -m robotpy sync. The photonlibpy version must match the PhotonVision version on the Pi.
- A printed AprilTag of the family and size your PhotonVision pipeline is set to (the official game size), taped flat to a board or wall. Tag numbers are printed under the tag.
- The cameras measured (measured=True; docs/VISION.md), and the robot's position set correctly first (example 43, or a real field where the cameras tell it).
- A big clear floor.

Equipment:

- A tape measure with millimeters
- Masking tape
- A printed AprilTag on a board
- A pen and the table below
- A long tape measure
- A phone stopwatch

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\45_scanthendrive\robot.py robot.py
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
2. Set the robot's position first. On a real field, just place the robot where the cameras can find a tag. On a practice floor, do example 43 first (then come back and deploy this example without moving the robot, or repeat the position setting after deploying). Restart the code with the robot at its start position, facing 90 degrees away from the tag, so it must search.
3. Someone has a hand on Enter. Enable in Autonomous and start the stopwatch. The robot spins until a tag is seen, aims at it, prints "Found the tag: driving to it", and drives to 1 m in front of the first tag in the field map.
4. Stop the watch when the robot stops. Disable. Measure the distance from the tag to the center of the robot, and the facing error. Write them down.
5. Repeat from two other start orientations (facing 180 degrees away, and 90 degrees the other way).
6. Test the safety: cover the tag and enable. After 8 seconds the search gives up and the auto ends (the console shows nothing more). Write what you saw.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Start | Time to finish (s) | Final distance from tag (m) | Facing error (degrees) |
|---|---|---|---|
| 90 left of the tag | | | |
| 180 | | | |
| 90 right of the tag | | | |

## What you should see

The robot searches, aims, announces it, and drives to about 1 m from the tag, within about 10 cm. With no tag it gives up after 8 seconds.

If it does not:

- The console says vision is off: VISION_ENABLED is False, or the deploy did not include photonlibpy (run py -m robotpy sync and deploy again).
- A camera never shows connected: the name in robot_settings.py does not match PhotonVision's exactly (capital letters matter), or the Pi is not on the robot network, or the photonlibpy and PhotonVision versions do not match.
- The final spot is wrong although the robot found the tag: the robot's starting position was not set (example 43).
- The robot spins forever: the 8 second timeout is missing, or the tag is out of the camera's view.

## The code to look at

```python
look = commands2.RunCommand(self.spin, self.drivetrain).until(self.sees)        # 1. spin until a tag is seen
center = commands2.RunCommand(self.aim, self.drivetrain).until(self.centered)   # 2. aim at it
```

## Key ideas

- **until(condition)** makes a command that normally never ends finish when the condition becomes True.
- **withTimeout is the safety net.** If the tag is never found the auto does not spin forever.
- **Combining ideas.** Searching (39), aiming (34) and driving to the tag's spot (35) are separate pieces; a SequentialCommandGroup chains them.
- **The position must be right.** The last step drives to a map position, so the robot must know where it is (example 43).

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change look.withTimeout(8.0) to look.withTimeout(2.0). Start the robot 180 degrees from the tag. What happens, and is that a good safety limit?

<details>
<summary>Explain this in detail</summary>

The search ends after 2 seconds before the robot has turned far enough, so the auto skips ahead without a tag. The next steps then run with nothing to aim at (aim gives no turn) and the final step drives to the field-map goal anyway. A timeout that is too short can skip an important step. Choose it from how long the step really needs, with margin.

</details>

### Exercise 2

Change the order: swap the position of look and center in the SequentialCommandGroup. What happens at the start?

<details>
<summary>Explain this in detail</summary>

The robot first tries to aim with no tag in view, which does nothing until the 3 second timeout, and only then searches. The order of a sequence is the order of events. Aiming only works after the tag has been found.

</details>

### Exercise 3

Change maxSpeedMps=1.0 to 2.5. Predict, then run it (only with plenty of room and someone on Disable).

<details>
<summary>Explain this in detail</summary>

The robot drives faster, up to MAX_SPEED_MPS (1.5 m/s) because every driving command is capped by robot_settings.py, so you get at most 1.5 m/s. The robot_settings.py limit protects you from a typo in robot.py.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

# 44: How much does the robot trust the cameras?

## What it does

Print the table the position filter uses to decide how much to trust a camera: the farther the tag, the less trust, and two tags are trusted more than one. Then print the trust for what the camera sees right now.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- The Orange Pi with PhotonVision running, with the cameras plugged in, named in the PhotonVision web page exactly the same as in CAMERAS in robot_settings.py (default names: front and back), and the Pi on the robot's network. docs/VISION.md walks through this.
- In robot_settings.py: VISION_ENABLED = True. In pyproject.toml: remove the # in front of photonlibpy. Then run once in the VS Code terminal (needs internet): py -m robotpy sync. The photonlibpy version must match the PhotonVision version on the Pi.
- A printed AprilTag of the family and size your PhotonVision pipeline is set to (the official game size), taped flat to a board or wall. Tag numbers are printed under the tag.
- The front camera's height and tilt correct (example 37).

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
copy examples\44_trustlevels\robot.py robot.py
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
2. Deploy and read the table the robot prints once at startup. Write the table in the notebook.
3. Hold the tag at 1 m, then 2 m, then 3 m in front of the front camera. For each, wait for the line "N tag(s) at X m: position trusted to about +-Y m" and write down Y and the printed distance.
4. Put a second tag next to the first (about 30 cm apart) so the camera sees both. Write Y again at the same distance. Does it get better (smaller)?
5. Compare: how many times bigger is the uncertainty at 3 m than at 1 m? Compare with the table.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Distance (m) | 1 tag: trusted to +- (m) | 2 tags: trusted to +- (m) |
|---|---|---|
| 1 | | |
| 2 | | |
| 3 | | |

Uncertainty at 3 m divided by uncertainty at 1 m (one tag): ______

## What you should see

The uncertainty grows quickly with distance (roughly with the square of the distance), and it is smaller with two tags than with one.

If it does not:

- The console says vision is off: VISION_ENABLED is False, or the deploy did not include photonlibpy (run py -m robotpy sync and deploy again).
- A camera never shows connected: the name in robot_settings.py does not match PhotonVision's exactly (capital letters matter), or the Pi is not on the robot network, or the photonlibpy and PhotonVision versions do not match.

## The code to look at

```python
for meters in (1.0, 2.0, 3.0, 4.0, 5.0):                     # try these distances
    one = filters.stdDevs(1, meters)[0]                      # trust numbers for one tag (x, y, heading)
    two = filters.stdDevs(2, meters)[0]                      # and for two tags
```

## Key ideas

- **Standard deviation is a way to say how unsure we are.** A small number (like 0.05 m) means we trust it to about 5 cm; a big number means we barely trust it.
- **The filter blends two sources.** The wheels say one thing and the camera says another. The less sure the camera is, the less it moves the robot's position.
- **Why distance matters.** One pixel of error covers more of the floor when the tag is far away, so far tags are less precise.
- **Why two tags help.** Two tags give two independent measurements that cross-check each other.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Add two more distances to the table loop: change (1.0, 2.0, 3.0, 4.0, 5.0) to (0.5, 1.0, 2.0, 4.0, 8.0). What pattern do you see in the one-tag column when the distance doubles?

<details>
<summary>Explain this in detail</summary>

Each time the distance doubles, the uncertainty becomes about four times bigger (it grows with distance squared, until a minimum floor stops it getting smaller at very close range). The filter treats far-away tags with much suspicion, so a tag at 8 m barely moves the robot's position.

</details>

### Exercise 2

Add a third column for three tags: change the print to also show filters.stdDevs(3, meters)[0]. Compare the three columns.

<details>
<summary>Explain this in detail</summary>

Three tags are trusted more than two, which are trusted more than one. The uncertainty is divided by the number of tags. The heading uncertainty is also huge for one tag (the filter never corrects heading from one tag), which is why the example only prints the first number.

</details>

### Exercise 3

Change the live line to print the heading uncertainty instead: use filters.stdDevs(len(ids), meters)[2] and change the +-m text to +-radians. What do you see with one tag, and with two?

<details>
<summary>Explain this in detail</summary>

With one tag the heading uncertainty is a huge number (1,000,000): the code never uses one tag to correct the heading, because one tag cannot tell the heading well. With two tags it is a normal small number. Heading comes from the gyro unless two tags are seen.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

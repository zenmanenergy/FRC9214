# 35: Drive up to an AprilTag

## What it does

Line up in front of an AprilTag automatically. Hold A and the robot drives itself to a spot 1 m in front of a tag, facing it, steering around field obstacles. The tag's spot comes from the field map; the robot's position comes from wheels, gyro and cameras together. Good for lining up to score or pick up.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A robot with the setup steps done, especially steps 9 and 10 (gyro and wheel size). Vision adds to those; it does not replace them.
- The Orange Pi with PhotonVision running, with the cameras plugged in, named in the PhotonVision web page exactly the same as in CAMERAS in robot_settings.py (default names: front and back), and the Pi on the robot's network. docs/VISION.md walks through this.
- In robot_settings.py: VISION_ENABLED = True. In pyproject.toml: remove the # in front of photonlibpy. Then run once in the VS Code terminal (needs internet): py -m robotpy sync. The photonlibpy version must match the PhotonVision version on the Pi.
- A printed AprilTag of the family and size your PhotonVision pipeline is set to (the official game size), taped flat to a board or wall. Tag numbers are printed under the tag.
- The cameras measured (measured=True; docs/VISION.md).
- The robot's position known: this example drives to a spot on the FIELD MAP, so the robot must know where it is on the field. On a real field the cameras tell it. On a practice floor, use example 43 first to set the position from a tag at the correct place.
- A big clear floor, and an Xbox controller in slot 0.

Equipment:

- A tape measure with millimeters
- Masking tape
- A printed AprilTag on a board
- A pen and the table below
- A long tape measure (5 m)

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\35_drivetotag\robot.py robot.py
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

1. Decide where the tag is: on a real field the tag is at its official place and nothing needs doing. On a practice floor, tape the tag at the height and place that your coach set up, and use example 43 to tell the robot its position.
2. Restart the robot code. The console prints the goal: "Goal: x=... y=... facing ... degrees". Write it down. This is the spot STOP_DISTANCE_M (1.0 m) in front of the first tag on the field map.
3. Put the robot about 3 m from the tag, a little to the side, where a camera sees a tag. Make sure there is a clear path.
4. Someone has a hand on Enter. Enable in Autonomous: the robot drives slowly (at most 1.5 m/s) to the goal and prints "Arrived in front of the tag".
5. Disable. Measure with the tape: from the tag's surface (the point on the floor right under the tag) to the center of the robot. It should be about 1.0 m. Measure the angle: is the robot facing the tag? Use the straight-edge method or the PhotonVision yaw.
6. Teleoperated: drive the robot somewhere else and hold A: it drives itself to the same spot again.
7. Repeat from three different starting positions and record.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Start position | Distance from tag at the end (m) | Facing error (degrees) |
|---|---|---|
| 1 | | |
| 2 | | |
| 3 | | |

## What you should see

The robot finishes about 1 m in front of the tag, facing it, within about 10 cm, from any starting position where it knew where it was.

If it does not:

- The console says vision is off: VISION_ENABLED is False, or the deploy did not include photonlibpy (run py -m robotpy sync and deploy again).
- A camera never shows connected: the name in robot_settings.py does not match PhotonVision's exactly (capital letters matter), or the Pi is not on the robot network, or the photonlibpy and PhotonVision versions do not match.
- It drives to the wrong place: the robot's position is wrong. Redo example 43, or make sure the cameras are measured and see a tag before you start.
- It does not move: the goal is None (vision is off) or the path was blocked by an obstacle in the field map.

## The code to look at

```python
self.goal = self.vision.poseInFrontOfTag(TAG_ID, STOP_DISTANCE_M)    # the spot in front of the tag
```

```python
x, y = self.goal.X(), self.goal.Y()
facing = self.goal.rotation().degrees()
return self.autos.driveTo(x, y, facing, maxSpeedMps=1.5)             # slowly (1.5 m/s at most)
```

```python
self.controller.a().whileTrue(self.driveToGoal())                # hold A: drive there by itself
```

- **poseInFrontOfTag(TAG_ID, 1.0)** looks the tag up in the field map and works out the spot 1 m in front of it, facing it.
- **autos.driveTo(x, y, heading)** uses PathPlanner to plan a path from wherever the robot is to that spot, and drive it.
- **whileTrue**: hold A to go, let go to stop and get control back.
- **maxSpeedMps=1.5** keeps it slow while you're testing.

## Key ideas

- **This needs measured cameras.** Driving to a spot only works if the robot knows where it is. Unmeasured cameras (measured=False) don't correct the position, so the robot goes where it thinks the spot is, using wheels only.
- **Field map.** Every tag's position is published by FIRST each season. The code loads it, so you name a tag number instead of measuring the field.
- **Pathfinding.** The robot plans around obstacles in the PathPlanner navgrid (deploy/pathplanner/navgrid.json).
- **Tuned, not guessed.** While it drives, PathPlanner's PID compares where the robot is with where the path says it should be and corrects. Its P, I and D are the position and heading gains from setup step 11 (00_11_autotuneposition). PathPlanner reads them when the robot code starts, so restart the code (or deploy) after tuning.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change STOP_DISTANCE_M = 1.0 to 2.0. Predict where the robot stops, then measure it.

<details>
<summary>Explain this in detail</summary>

The robot stops 2 m in front of the tag instead of 1 m. The goal pose is calculated from the tag's position and the way it faces, plus this distance along the direction the tag faces.

</details>

### Exercise 2

Change TAG_ID = None to a specific tag number that is on your field map, for example TAG_ID = 7. Predict the new goal and run it.

<details>
<summary>Explain this in detail</summary>

The goal moves to 1 m in front of tag 7 instead of the first tag in the map. None means the first tag on the field. Use a number when the match needs a particular one.

</details>

### Exercise 3

Change maxSpeedMps=1.5 to 0.5. Time the drive. How much longer does it take, and why is a slower test sometimes better?

<details>
<summary>Explain this in detail</summary>

It takes about three times longer on the straight parts. A slower test is gentler, safer in small spaces, and easier for the cameras (less blur), so it is a good choice when you first try something.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

# 43: Tell the robot where it is, using a tag

## What it does

Place the robot exactly 1 m in front of a tag, facing it, then press Y. The robot's position is set to that spot on the field map, even while disabled. After that driveTo, paths and the dashboard position start from the right place.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A robot with the setup steps done, especially steps 9 and 10 (gyro and wheel size). Vision adds to those; it does not replace them.
- The Orange Pi with PhotonVision running, with the cameras plugged in, named in the PhotonVision web page exactly the same as in CAMERAS in robot_settings.py (default names: front and back), and the Pi on the robot's network. docs/VISION.md walks through this.
- In robot_settings.py: VISION_ENABLED = True. In pyproject.toml: remove the # in front of photonlibpy. Then run once in the VS Code terminal (needs internet): py -m robotpy sync. The photonlibpy version must match the PhotonVision version on the Pi.
- A printed AprilTag of the family and size your PhotonVision pipeline is set to (the official game size), taped flat to a board or wall. Tag numbers are printed under the tag.
- An Xbox controller in slot 0.

Equipment:

- A tape measure with millimeters
- Masking tape
- A printed AprilTag on a board
- A pen and the table below
- A long tape measure
- A square (or a right-angle corner of a table or board) to line up the robot with the tag

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\43_setposehere\robot.py robot.py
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

1. Tape the tag flat to a wall or a rigid board at the same height as the field's tag (the center of the tag at the height given by the field map; ask your coach for it), so the camera sees it near the middle of its picture. The tag must face the room. The goal says 1 m in front of the tag, along the direction the tag faces (straight out from its center).
2. Mark the spot on the floor: measure 1.0 m straight out from the tag, perpendicular to the wall (use the square). Put a tape cross there. The center of the robot goes on the cross.
3. Place the robot's center exactly on the cross, with the front of the robot facing the tag squarely: use the straight edge along the front of the robot and check it is parallel to the wall the tag is on.
4. With the robot disabled, press Y on the controller. The console prints the old position, the new position, and the heading. Write them down. The new position is the goal 1 m in front of the first tag on the field map.
5. Open Elastic and look at the Field widget: the robot icon is now at that position.
6. Enable in Teleoperated and drive about 1 m straight back from the tag. Read the position on the dashboard (example 29 shows how) and compare with the tape measurement: the position should have changed by about 1 m.
7. Press Y again with the robot back on the cross: it should return to the goal position.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Check | Result |
|---|---|
| Position before pressing Y | |
| Position after pressing Y | |
| Heading after pressing Y (degrees) | |
| After driving back 1 m: position change (m) | |
| Tape-measured change (m) | |

## What you should see

After pressing Y the robot's reported position is 1.0 m in front of the tag on the field map, facing it. After driving, the position changes by the distance you measure.

If it does not:

- The console says vision is off: VISION_ENABLED is False, or the deploy did not include photonlibpy (run py -m robotpy sync and deploy again).
- A camera never shows connected: the name in robot_settings.py does not match PhotonVision's exactly (capital letters matter), or the Pi is not on the robot network, or the photonlibpy and PhotonVision versions do not match.
- The position does not change: the Y press did not register (check the controller in slot 0), or vision is off (the console says so).
- The position jumps to somewhere strange: the tag number used is not the tag you are facing. Set TAG_ID to its number.

## The code to look at

```python
spot = self.vision.poseInFrontOfTag(TAG_ID, GOAL_M)          # the spot GOAL_M in front of the tag
self.drivetrain.resetOdometry(spot)                          # now it knows
```

## Key ideas

- **A robot does not know where it is until you tell it.** Wheels and gyro only measure changes. A starting position must come from somewhere: a known mark, a path start, or a camera.
- **ignoringDisable(True)** lets a command run while the robot is disabled, so you can set the position before the match starts.
- **Calibration by placing.** You put the robot in a known place and tell the code. Everything after is relative to that.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change GOAL_M = 1.0 to 2.0. Place the robot 2.0 m in front of the tag and press Y. What do the printed x and y do compared with before?

<details>
<summary>Explain this in detail</summary>

They move 1 m farther from the tag along the direction the tag faces (x or y changes by about 1 m, depending on which way the tag faces on the field map). The number says how far in front of the tag the robot IS. If you press Y with the robot somewhere else, the robot will have the wrong idea of where it is.

</details>

### Exercise 2

Set TAG_ID = 7 (a tag number that exists on your map) and press Y while facing a different tag. What does the position show, and what is wrong?

<details>
<summary>Explain this in detail</summary>

The robot's reported position is 1 m in front of tag 7, not the tag it faces. The code trusts the number you give it. Wrong information in means a wrong position out, and every later move would be wrong. Always set the number to match the tag you actually use.

</details>

### Exercise 3

Change .ignoringDisable(True) to .ignoringDisable(False). Press Y while disabled, then enable and press Y again. What differs?

<details>
<summary>Explain this in detail</summary>

While disabled, pressing Y no longer does anything, because the command is not allowed to run when disabled. It only works once enabled. Being able to set the position while disabled is convenient when you are lining up the robot before a match.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

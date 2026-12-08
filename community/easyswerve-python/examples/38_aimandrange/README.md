# 38: Aim at a tag and hold a distance

## What it does

Hold A and the robot turns to point at a tag and drives forward or backward to stay 1.5 m away from it, using the camera alone.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A robot with the setup steps done, especially steps 9 and 10 (gyro and wheel size). Vision adds to those; it does not replace them.
- The Orange Pi with PhotonVision running, with the cameras plugged in, named in the PhotonVision web page exactly the same as in CAMERAS in robot_settings.py (default names: front and back), and the Pi on the robot's network. docs/VISION.md walks through this.
- In robot_settings.py: VISION_ENABLED = True. In pyproject.toml: remove the # in front of photonlibpy. Then run once in the VS Code terminal (needs internet): py -m robotpy sync. The photonlibpy version must match the PhotonVision version on the Pi.
- A printed AprilTag of the family and size your PhotonVision pipeline is set to (the official game size), taped flat to a board or wall. Tag numbers are printed under the tag.
- The front camera's up_m and tilt_up_deg correct in robot_settings.py (example 37 checks them): the distance depends on them.
- An Xbox controller in slot 0.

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
copy examples\38_aimandrange\robot.py robot.py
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
2. Mark a line on the floor 1.5 m from the wall under the tag (the goal distance, measured along the floor to the camera lens).
3. Put the robot about 3 m from the tag, roughly facing it, with a clear path. Enable in Teleoperated.
4. Hold A. The robot should drive toward the tag, turning to keep it centered, and stop about 1.5 m away.
5. While still holding A, walk the tag (carry the board) back 50 cm: the robot follows backward to keep its distance. Move it closer: the robot backs away.
6. Release A: the robot stops following and the sticks drive again.
7. When it settles, measure the real distance from the wall to the camera lens. Write it down. Repeat from 2 more starting points.
8. Hold A with the tag out of sight: the robot should stand still.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Run | Starting distance (m) | Stopped at (m, tape measure) | Error from 1.5 (cm) | Centered? |
|---|---|---|---|---|
| 1 | | | | |
| 2 | | | | |
| 3 | | | | |

## What you should see

The robot stops about 1.5 m from the tag (within about 10 cm), faces it, and follows if the tag moves.

If it does not:

- The console says vision is off: VISION_ENABLED is False, or the deploy did not include photonlibpy (run py -m robotpy sync and deploy again).
- A camera never shows connected: the name in robot_settings.py does not match PhotonVision's exactly (capital letters matter), or the Pi is not on the robot network, or the photonlibpy and PhotonVision versions do not match.
- It drives the wrong way: the sign of the distance error is flipped, or the camera name is wrong (the back camera would see things behind the robot).
- It never settles and keeps rocking: lower RANGE_GAIN and AIM_GAIN (exercise 1).

## The code to look at

```python
error = meters - GOAL_M                                  # + = too far, - = too close
forward = max(-0.3, min(0.3, error * RANGE_GAIN))        # drive toward the goal distance, gently
self.drivetrain.drive(forward, 0, turn, False)           # False = relative to the robot
```

## Key ideas

- **Two P controllers at once.** The turn speed is proportional to how far off center the tag is (yaw), and the forward speed is proportional to how far from the goal distance the robot is. Each reduces its own error.
- **Robot-relative driving.** The camera sees things relative to the robot, so the commands are relative to the robot (the last argument False), not the field.
- **No tag means stop.** The safest thing a vision controller can do when it loses its input is to stand still.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change GOAL_M = 1.5 to 2.5. Predict where the robot stops and measure it.

<details>
<summary>Explain this in detail</summary>

The robot stops 2.5 m from the tag. GOAL_M is the distance the controller aims for: the error is zero when the measured distance equals it. Measure with a tape to check that the camera's distance, and therefore the stop, is accurate.

</details>

### Exercise 2

Change RANGE_GAIN = 0.4 to 1.5. Predict what the robot does when it is 1 m too far, then try it. Disable if it rocks wildly.

<details>
<summary>Explain this in detail</summary>

A larger gain drives hard even for a small error, so the robot reaches the goal faster but overshoots and rocks back and forth (it may also hit the 0.3 limit and stop being proportional). The gain is the same as the P in a PID: higher is faster until it becomes unstable.

</details>

### Exercise 3

Remove the clamp on the forward speed: change forward = max(-0.3, min(0.3, error * RANGE_GAIN)) to forward = error * RANGE_GAIN. With GOAL_M = 1.5 and the robot 4 m away, what speed would that ask for, and why was the clamp there?

<details>
<summary>Explain this in detail</summary>

The error is 2.5 m, times 0.4 is 1.0, so the robot would ask for full speed (100 percent) from far away: fast and dangerous in a small room. The clamp limits it to 0.3 (30 percent). Always limit the output of a controller that turns a measurement into a motor speed.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

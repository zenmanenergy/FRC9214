# 46: Warn the driver when a camera drops out

## What it does

Watch each camera's connection. If one that was working stops sending pictures, the controller rumbles for a second and the console says which camera and how many times it has dropped.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- The Orange Pi with PhotonVision running, with the cameras plugged in, named in the PhotonVision web page exactly the same as in CAMERAS in robot_settings.py (default names: front and back), and the Pi on the robot's network. docs/VISION.md walks through this.
- In robot_settings.py: VISION_ENABLED = True. In pyproject.toml: remove the # in front of photonlibpy. Then run once in the VS Code terminal (needs internet): py -m robotpy sync. The photonlibpy version must match the PhotonVision version on the Pi.
- A printed AprilTag of the family and size your PhotonVision pipeline is set to (the official game size), taped flat to a board or wall. Tag numbers are printed under the tag.
- An Xbox controller with rumble in slot 0.

Equipment:

- A phone stopwatch
- A pen and the table below

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\46_cameraalert\robot.py robot.py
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

1. Deploy this example. Enable in Teleoperated (or leave disabled: it works in every mode). Hold the controller.
2. Unplug the front camera's USB cable from the Orange Pi (or turn off the camera in the PhotonVision web page). Start the stopwatch at the moment you unplug it.
3. Note how long until the controller rumbles and the console says CAMERA LOST: front (drop number 1). Write it down.
4. Plug the camera back in. Note how long until the console says Camera back: front. Write it down.
5. Do it again for the back camera.
6. Unplug the front camera a second time: the drop number should be 2.
7. Unplug the whole Orange Pi's power: both cameras should be reported lost.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Test | Time until noticed (s) | Console message | Rumble felt? |
|---|---|---|---|
| Front unplugged | | | |
| Front plugged back | | | |
| Back unplugged | | | |
| Front unplugged again (drop number) | | | |
| Pi powered off | | | |

## What you should see

The controller rumbles for about a second whenever a camera is lost, and the console reports which camera and the count. When a camera returns, the console says so.

If it does not:

- The console says vision is off: VISION_ENABLED is False, or the deploy did not include photonlibpy (run py -m robotpy sync and deploy again).
- A camera never shows connected: the name in robot_settings.py does not match PhotonVision's exactly (capital letters matter), or the Pi is not on the robot network, or the photonlibpy and PhotonVision versions do not match.
- No rumble: the controller does not support rumble, or it is in a different slot.

## The code to look at

```python
if was and not up:                                       # it just dropped out:
    self.drops[name] = self.drops.get(name, 0) + 1       # count it
    self.rumbleUntil = now + RUMBLE_S                    # and rumble for a while
```

## Key ideas

- **Detect a change, not a state.** The code remembers the last state and reacts only when it changes (was connected, now not).
- **Dictionaries keep one value per camera.** wasUp and drops hold a value for each camera name.
- **Alerts for the driver.** Nobody reads the console in a match, but a rumble is felt immediately.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change RUMBLE_S = 1.0 to 3.0. Unplug a camera. How long does the rumble last, and is longer better in a match?

<details>
<summary>Explain this in detail</summary>

The rumble lasts 3 seconds. A longer rumble is harder to miss, but it can also distract the driver. One second is a quick tap on the shoulder. Pick the length by what the driver needs.

</details>

### Exercise 2

Add a message when a camera is lost for a long time: add self.lostAt = {} in robotInit, set self.lostAt[name] = now when it drops, and print the number of seconds lost when it comes back: print(f"Camera back: {name} after {now - self.lostAt[name]:.1f} s"). Test with an unplug.

<details>
<summary>Explain this in detail</summary>

The message tells you how long the camera was gone, for example 4.2 s. Recording the time a problem started lets you measure how long it lasted. Knowing the usual outage length helps decide whether it is a loose cable (short) or a crashed Pi (long).

</details>

### Exercise 3

Remove the first-time guard: change was = self.wasUp.get(name, up) to was = self.wasUp.get(name, True). Deploy with a camera that is not connected yet. What do you notice at startup?

<details>
<summary>Explain this in detail</summary>

At startup the robot assumes every camera was connected, so a camera that has not connected yet looks like it was just lost: you get a false CAMERA LOST alert (and a rumble) in the first moments. The original code uses up as the default, meaning no change on the first look. Choosing the starting assumption carefully avoids false alarms.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

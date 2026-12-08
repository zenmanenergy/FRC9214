# 32: What do the cameras see?

## What it does

Check that both cameras on the Orange Pi are working. PhotonVision runs on the Pi, finds AprilTags in each camera's picture, and sends the results to the roboRIO over the network. It prints whether each camera (front and back) is connected, which tag numbers it sees, and where the robot is getting its position from: once at the start, then a line each time one of those changes, so the console doesn't flood.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A robot with the setup steps done, especially steps 9 and 10 (gyro and wheel size). Vision adds to those; it does not replace them.
- The Orange Pi with PhotonVision running, with the cameras plugged in, named in the PhotonVision web page exactly the same as in CAMERAS in robot_settings.py (default names: front and back), and the Pi on the robot's network. docs/VISION.md walks through this.
- In robot_settings.py: VISION_ENABLED = True. In pyproject.toml: remove the # in front of photonlibpy. Then run once in the VS Code terminal (needs internet): py -m robotpy sync. The photonlibpy version must match the PhotonVision version on the Pi.
- A printed AprilTag of the family and size your PhotonVision pipeline is set to (the official game size), taped flat to a board or wall. Tag numbers are printed under the tag.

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
copy examples\32_visionstatus\robot.py robot.py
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
2. Put the robot on the floor about 2 m in front of the tag, with at least 30 cm clear around it so it can spin slowly.
3. With the robot Disabled, read the console: the first line says where the robot position comes from ("Vision: ..."), and then one line per camera: connected, not connected, sees tags [...] or sees no tags. Write down what each camera says.
4. Cover the front camera's lens with your hand: the front line changes to "sees no tags". Uncover it: it changes back. Write down both lines.
5. Unplug the front camera's cable from the Pi (or switch it off in PhotonVision): the line changes to "not connected". Plug it back in and write what happens.
6. Enable in Autonomous. The robot spins slowly in place for 10 seconds. Watch the console while it spins: the front camera sees the tag as it passes, then the back camera does (the tag's number is printed). Write the lines that appear, in order.
7. Open Elastic and look under Vision/: for each camera it shows accepted, rejected and the last reject reason. Write down one reject reason if any appears.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Check | What the console said |
|---|---|
| Vision status line | |
| Front camera, disabled | |
| Back camera, disabled | |
| Front camera covered | |
| Front camera unplugged | |
| Tag number seen during the spin | |
| One Vision/ reject reason from Elastic | |

## What you should see

Both cameras report connected. When the robot spins, each camera in turn reports sees tags [N] with the right tag number. Covering a lens, or unplugging it, changes its line, and the status line says where the position comes from (for example wheels + gyro, until the cameras are measured).

If it does not:

- The console says vision is off: VISION_ENABLED is False, or the deploy did not include photonlibpy (run py -m robotpy sync and deploy again).
- A camera never shows connected: the name in robot_settings.py does not match PhotonVision's exactly (capital letters matter), or the Pi is not on the robot network, or the photonlibpy and PhotonVision versions do not match.

## The code to look at

```python
status = self.vision.status                                 # where the position comes from right now
if status != self.lastSeen.get("status"):                   # changed since last time?
    self.lastSeen["status"] = status                        # remember it
    print(f"Vision: {status}")                              # and print it
```

```python
for name in self.vision.cameraNames():                      # repeat for each camera ("front", "back")
    if not self.vision.isConnected(name):                   # camera not sending pictures?
        now_sees = "not connected"
    else:                                                   # otherwise:
        tags = self.vision.tagsSeen(name)                   # the tag numbers it sees now
        now_sees = f"sees tags {tags}" if tags else "sees no tags"
    if now_sees != self.lastSeen.get(name):                 # different from last time?
        self.lastSeen[name] = now_sees                      # remember it
        print(f"  {name:6} {now_sees}")                     # :6 = pad the name to 6 letters
```

```python
return self.drivetrain.driveFor(10.0, turn=0.1)             # slow spin: the cameras sweep around
```

- **self.drivetrain.vision** is the camera system. The Drivetrain builds it from CAMERAS in robot_settings.py, so robot.py doesn't have to.
- **vision.status** is one sentence saying where the position comes from: wheels + gyro only, or wheels + gyro + camera.
- **isConnected(name)** is True while that camera is sending pictures. **tagsSeen(name)** lists the tag numbers in its picture right now.

## Key ideas

- **Seeing a tag is not the same as using it.** The robot throws away bad sightings (too far, blurry, robot spinning fast). On the real robot, unmeasured cameras (measured=False) are watch only: they show tags but never move the robot's position.
- **Nothing breaks without the Pi.** If a camera is unplugged or the Pi is off, the robot keeps driving on wheels and gyro. That's on purpose.
- **Two cameras, two views.** Front and back together see tags in more directions, so the robot gets corrected more often.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change the print interval: find if now - self.lastPrint < 0.5 and change 0.5 to 5.0. Cover and uncover the lens. How long until the console tells you?

<details>
<summary>Explain this in detail</summary>

It takes up to 5 seconds to notice. robotPeriodic runs 50 times a second but the code only looks about every 5 seconds now. The code also prints only when something changes, so the console stays quiet when nothing happens. Checking less often saves work but makes the report slower to react.

</details>

### Exercise 2

Change turn=0.1 in the auto to turn=0.05. Predict how the spin changes and whether the tag will still be seen. Run it.

<details>
<summary>Explain this in detail</summary>

The robot spins half as fast, so the tag stays in a camera's view for twice as long, which makes it much more likely to be seen (a fast spin can blur the tag, and the camera can miss it). Slower scanning is better for seeing small or far tags.

</details>

### Exercise 3

Change the line print(f"  {name:6} {now_sees}") so it also prints how many tags: use now_sees = f"sees {len(tags)} tag(s) {tags}". Deploy, and hold two different tags in the camera's view.

<details>
<summary>Explain this in detail</summary>

The console now says sees 2 tag(s) [3, 7] (the numbers of your tags). tagsSeen returns a list, so len() gives how many. The number of tags matters later: two tags give a much more trusted position than one (example 44).

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

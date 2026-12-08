# 41: Show what the cameras see on the dashboard

## What it does

Publish each camera's connection, the tag numbers it sees, and the best tag's yaw, pitch and size to the dashboard so you can watch them change in Elastic.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- The Orange Pi with PhotonVision running, with the cameras plugged in, named in the PhotonVision web page exactly the same as in CAMERAS in robot_settings.py (default names: front and back), and the Pi on the robot's network. docs/VISION.md walks through this.
- In robot_settings.py: VISION_ENABLED = True. In pyproject.toml: remove the # in front of photonlibpy. Then run once in the VS Code terminal (needs internet): py -m robotpy sync. The photonlibpy version must match the PhotonVision version on the Pi.
- A printed AprilTag of the family and size your PhotonVision pipeline is set to (the official game size), taped flat to a board or wall. Tag numbers are printed under the tag.
- Elastic connected to the robot.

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
copy examples\41_visiondashboard\robot.py robot.py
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
2. Open Elastic and connect to the robot. In the list of sources find Vision Example. Drag these onto a tab: front connected, front tags, front yaw (deg), front pitch (deg), front size (% of picture). Do the same for back.
3. Hold the tag in front of the front camera at 1 m. Write the numbers you see. Move the tag left, right, up and down by about 20 cm each and watch the yaw and pitch change. Write down which direction makes each number go up.
4. Move the tag from 1 m to 3 m away. Write the size at each distance (it shrinks as the tag moves away).
5. Cover the lens: tags becomes none, yaw and pitch become 0.
6. Hold two different tags in view: tags lists both numbers.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Test | yaw (deg) | pitch (deg) | size (%) |
|---|---|---|---|
| Tag centered at 1 m | | | |
| Tag 20 cm right | | | |
| Tag 20 cm left | | | |
| Tag 20 cm up | | | |
| Tag at 2 m | | | |
| Tag at 3 m | | | |

## What you should see

Yaw is positive when the tag is right of center and pitch is positive when it is above center. Size shrinks about four times when the distance doubles (area is proportional to one over distance squared).

If it does not:

- The console says vision is off: VISION_ENABLED is False, or the deploy did not include photonlibpy (run py -m robotpy sync and deploy again).
- A camera never shows connected: the name in robot_settings.py does not match PhotonVision's exactly (capital letters matter), or the Pi is not on the robot network, or the photonlibpy and PhotonVision versions do not match.
- The numbers do not appear in Elastic: Elastic is not connected, or you looked in the wrong folder (Vision Example/ , not Vision/).

## The code to look at

```python
key = PREFIX + name                                          # e.g. "Vision Example/front"
self.board.putBoolean(key + " connected", self.vision.isConnected(name))
self.board.putNumber(key + " yaw (deg)", tag.getYaw() if tag else 0.0)
```

## Key ideas

- **The dashboard is a window into the robot.** Anything you putNumber appears there live; it is the quickest way to see what a sensor reports.
- **A name per value.** Slashes in the name group values into folders.
- **A value for no tag.** When nothing is seen, the code shows 0 instead of crashing: always plan for None.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change PREFIX = "Vision Example/" to "My Cameras/". Where do the numbers appear now, and what happens to the widgets you already dragged?

<details>
<summary>Explain this in detail</summary>

The numbers appear under My Cameras/ and the old widgets stop updating (they keep their last values, because nothing writes to the old names). Widgets are linked to names, not to the code. Changing a name breaks the link.

</details>

### Exercise 2

Add a new line in the loop: self.board.putNumber(key + " area x yaw", (tag.getArea() * tag.getYaw()) if tag else 0.0). Predict whether it is useful, and look at it.

<details>
<summary>Explain this in detail</summary>

It is a made-up number, so it is not useful by itself, but it shows that you can publish anything you calculate. The dashboard gets whatever number you give it. Only publish values that mean something to the person reading them, and name them clearly.

</details>

### Exercise 3

Change tag.getArea() to tag.getPitch() in the size line (leave the label). What do you see, and what is the danger?

<details>
<summary>Explain this in detail</summary>

The "size" widget now shows the pitch, which is a different quantity. The label says size but the number is pitch. Mislabeled values are dangerous: a person trusts the label. Keep the name and the number in agreement.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

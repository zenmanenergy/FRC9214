# 47: Check the Orange Pi connection

## What it does

The Orange Pi runs PhotonVision, which finds AprilTags in the camera pictures and sends the results to the roboRIO over the robot's network. This example prints, in plain words, whether each link in that chain works: the Pi is on the network, the Pi publishes the camera names the robot code expects, and the pictures are arriving. Use it before every other vision example, and any time vision stops working.

## Before you start

You need:

- The Orange Pi set up with PhotonVision. If it is not set up yet, do orangepi/README.md first (it is in the project folder, next to robot_settings.py).
- In robot_settings.py: VISION_ENABLED = True. In pyproject.toml: remove the # in front of photonlibpy. Then run once in the VS Code terminal (needs internet): py -m robotpy sync. The photonlibpy version must match the PhotonVision version on the Pi.
- The robot's wiring entered in robot_settings.py (setup step 0). You do not need the wheels to be tuned: this example does not drive.
- Nothing else. You do not need a printed AprilTag for steps 1 to 5; step 6 uses one.

Equipment:

- A pen and the table below
- One printed AprilTag (optional, for step 6)

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\47_piconnection\robot.py robot.py
```

   This replaces your robot.py with this example's. Your robot_settings.py is not touched. To put the starting robot back later, run copy examples\01_basic\robot.py robot.py.
4. Turn the robot on and wait about one minute. Connect the laptop to the robot's Wi-Fi (its name starts with your team number), or plug a USB cable from the laptop into the roboRIO.
5. Open the Driver Station. The Communications light and the Robot Code light should be green.
6. In the VS Code terminal type this and press Enter:

```
py -m robotpy deploy
```

   Wait until it says the deploy succeeded. The terminal then shows what the robot prints. Press Ctrl+C to stop watching; the robot keeps running. The Driver Station console (the Messages area) shows the same lines.

### B. Run it

This example does not move the robot, so you can leave it disabled. Do not enable it.

1. First lines: the console prints the camera names the robot code expects (from robot_settings.py) and the vision status. Write the names in the table.
2. Wait 5 seconds. A block starting with "---- Pi connection check ----" appears. Read it line by line and write what it says.
3. Line 1 lists the computers on the robot network. The Pi should be in the list. Turn the Pi off (unplug its power) and watch: the line changes and line 2 says the Pi publishes no cameras. Plug it back in and wait about 40 seconds for it to boot. Write how long until each line came back.
4. Open the PhotonVision page (http://photonvision.local:5800 or the Pi's static address) and look at the camera names on the Cameras tab. Compare each one letter by letter with line 3. The names must be exactly the same, capital letters included.
5. Unplug one camera's USB cable from the Pi. Line 3 for that camera should change. Plug it back in.
6. Hold a printed AprilTag in front of a camera. Line 3 should say sees tags and the tag number. Write the number printed under the tag and check that it matches.

## Write down

| Question | Your answer |
|---|---|
| Camera names the robot code expects | |
| Camera names the Pi publishes (line 2) | |
| Does each name match exactly? | |
| Seconds for the Pi to come back after power off | |
| Message when a camera was unplugged | |
| Tag number printed under the tag | |
| Tag number line 3 reported | |

## What you should see

With everything working, after the Pi has booted: line 1 lists the Pi, line 2 lists your camera names, and line 3 says connected for each camera.

If it does not:

- Line 0 says Vision is OFF: VISION_ENABLED is False, or photonlibpy is not installed. Fix robot_settings.py or pyproject.toml, run py -m robotpy sync, and deploy.
- Line 1 shows no Pi, and line 2 says no cameras: the Pi is off, not plugged into the robot's radio, or on a different network. Check the Pi's power light and its Ethernet cable. Open http://photonvision.local:5800 from the laptop on the robot network.
- Line 2 lists names, but line 3 says NOT on the Pi: the name in robot_settings.py (CAMERAS) is not the same as in PhotonVision. Change one of them so they match exactly.
- Line 3 says name found, but no pictures: the camera is unplugged or crashed, the pipeline is not AprilTag, or photonlibpy and PhotonVision are different versions. The Driver Station also prints a version warning when they differ. Put the same version in pyproject.toml as the one shown on the Settings page of PhotonVision.

## The code to look at

```python
published = sorted(self.nt.getTable("photonvision").getSubTables())  # camera names the Pi publishes
...
if name not in published:                                    # the Pi does not publish that name?
    lines.append(f"3. {name}: NOT on the Pi. ...")
```

## Key ideas

- **The Pi and the roboRIO only share a network.** Nothing runs "on" the other computer. The Pi publishes numbers, and the roboRIO reads them from the shared NetworkTables.
- **Names are the link.** The camera name typed in PhotonVision is the table name the roboRIO looks for. One different letter and the robot sees nothing.
- **A report that prints only changes.** The code remembers the last report and prints a new one only when it differs, so the console stays readable.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

In robot_settings.py change the first camera name from "front" to "Front" (capital F). Deploy. What does line 3 say, and why?

<details>
<summary>Explain this in detail</summary>

Line 3 says the camera is NOT on the Pi. The robot code now looks for a table called Front, but the Pi publishes front. Computers compare names letter by letter, so a capital letter makes it a different name. This is the most common vision mistake. Put the name back to front afterwards.

</details>

### Exercise 2

Change CHECK_EVERY_S = 1.0 to 5.0. Unplug a camera. How long until the console reports it, and what is the trade-off?

<details>
<summary>Explain this in detail</summary>

It reports the change within about 5 seconds instead of 1. A longer wait uses less of the roboRIO's time and fills the console less, but you notice problems later. A shorter wait notices quickly but checks more often.

</details>

### Exercise 3

Add a new line to the report that shows how many computers are connected: after the clients line, add lines.append(f"   ({len(clients)} connected)"). Turn the Pi off and on. What does the count do?

<details>
<summary>Explain this in detail</summary>

The count drops by one when the Pi turns off, and rises again when it has booted and reconnected. len(clients) is the number of items in the list. Counting is a simple way to see that something joined or left the network without reading every name.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

## Next

- Example 32: what each camera sees, tag by tag.
- Example 41: show the cameras on the dashboard.
- Example 46: rumble when a camera drops out.

[Back to the examples list](../README.md)

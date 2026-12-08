# 24: Slow mode

## What it does

Hold the left trigger to drive at 30 % speed for careful lining up.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- An Xbox controller in slot 0, with working analog triggers.

Equipment:

- A tape measure
- A phone stopwatch
- Masking tape

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\24_slowmode\robot.py robot.py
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

1. Put the robot on the floor with a clear straight run of at least 3 m in front of it, facing away from you. Mark a start line and a finish line 3 m apart with tape.
2. Enable in Teleoperated. Push the left stick all the way forward without touching the trigger and time the robot across the 3 m (start the stopwatch when the front bumper crosses the start line; stop it at the finish line). Calculate the speed: distance divided by time. Write it down. It should be close to MAX_SPEED_MPS (less during the speed-up).
3. Go back to the start. Pull the left trigger more than halfway and push the stick all the way forward. Time the same 3 m. The speed should be about 30 percent of the first (0.3).
4. Check what happens with the trigger partly pulled: pull it only a little (less than halfway). It stays at full speed, because the code checks if the trigger is past halfway. Write what you saw.
5. Calculate the ratio of the two speeds and compare with 0.3.

### Or try it in the simulator (no robot needed)

1. Open the project folder in VS Code and the terminal (Ctrl+backtick).
2. Run the copy command from step A.3 above.
3. Run this once (needs internet), then start the simulator:

```
py -m robotpy sync
py -m robotpy sim
```

4. In the simulator, use a controller and watch the robot's speed on the Field. The robot moves on the Field widget. Close the window to quit.

The simulator cannot do the tape-measure or look-at-the-wheel steps; those need the real robot.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Run | Trigger | Time for 3 m (s) | Speed (m/s) |
|---|---|---|---|
| 1 | not pulled | | |
| 2 | pulled past halfway | | |
| 3 | pulled a little (under halfway) | | |

Ratio of speeds (run 2 / run 1): ______ (expect about 0.3)

## What you should see

Full stick without the trigger drives near MAX_SPEED_MPS. With the trigger pulled it drives at about 30 percent of that. A light trigger pull changes nothing.

If it does not:

- The ratio is far from 0.3: the speed-up takes longer on a short run. Use a longer run, or measure speed in the middle of the run only.
- The trigger does nothing: check the controller in the Driver Station, and that the trigger axis moves (the USB tab).

## The code to look at

```python
self.drivetrain.setDefaultCommand(                           # what the drivetrain does when nothing else runs:
    commands2.RunCommand(self.driveSlow, self.drivetrain)    # call driveSlow every loop
)
```

```python
slow = pad.getLeftTriggerAxis() > 0.5                        # left trigger pulled more than halfway?
speed = 0.3 if slow else 1.0                                 # 30 % speed if so, otherwise full speed
```

```python
forward = -wpimath.applyDeadband(pad.getLeftY(), 0.1)        # stick up = forward (ignore tiny moves)
```

```python
f, l, t = forward * speed, left * speed, turn * speed        # slow all three down
self.drivetrain.drive(f, l, t, True)                         # drive (True = field-relative)
```

- **setDefaultCommand** sets what the drivetrain does when no other command is using it. driveWithController (01) does this for you; here it's written out.
- **RunCommand** calls driveSlow 50 times a second, forever.
- **getLeftTriggerAxis()** reads how far the trigger is pressed, from 0 to 1.
- **applyDeadband** ignores tiny stick movements, so a stick that doesn't center perfectly doesn't creep the robot.
- **The minus sign:** pushing a stick forward reads as negative, so it's flipped.
- **drive(forward, left, turn, True)** is the basic driving method: three speeds and field-relative.

## Key ideas

- **The default command** is how teleop driving works under the hood.
- **Reading the controller directly** lets you shape driving however you like.
- **One-line if:** a if condition else b picks between two values.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change speed = 0.3 if slow else 1.0 to speed = 0.5 if slow else 1.0. Predict the new slow speed in m/s, then measure it over 3 m.

<details>
<summary>Explain this in detail</summary>

The slow speed is 0.5 x MAX_SPEED_MPS, which is 0.75 m/s with MAX_SPEED_MPS = 1.5. The number is a fraction of the top speed. The ratio of slow speed to fast speed is 0.5 now.

</details>

### Exercise 2

Change slow = pad.getLeftTriggerAxis() > 0.5 to > 0.1. Pull the trigger a little. What changes?

<details>
<summary>Explain this in detail</summary>

Slow mode now starts after a very light pull (10 percent). The number 0.5 is the threshold: how far the trigger has to travel to count as pressed. A smaller number makes the mode kick in sooner, and could turn on by accident if the trigger rests slightly pulled.

</details>

### Exercise 3

Slow only the driving, not the turning: change f, l, t = forward * speed, left * speed, turn * speed to f, l, t = forward * speed, left * speed, turn. Spin the right stick with and without the trigger. What do you notice?

<details>
<summary>Explain this in detail</summary>

The spin rate no longer changes when the trigger is pulled, while forward and sideways speed still slow down. You can pick which of the three numbers (forward, left, turn) each button affects. Many drivers like slow driving but normal turning.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

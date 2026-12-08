# 23: Robot-relative driving

## What it does

Drive like a remote-control car: pushing forward moves the way the robot's front points.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- An Xbox controller in slot 0.

Equipment:

- Masking tape

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\23_robotrelative\robot.py robot.py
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

1. Put the robot on the floor with 1 m clear around it, facing away from you. Restart the robot code.
2. Enable in Teleoperated. Push the left stick forward: the robot drives the way it faces. Push left: it slides to its left.
3. Test the difference with field-relative driving: turn the robot by hand (disabled) so it faces sideways. Enable and push the stick forward: because this example is robot-relative, the robot drives the way IT faces now (sideways relative to you). In example 01 (field-relative) it would still drive away from you.
4. Spin the robot with the right stick while pushing the left stick forward. In robot-relative mode the robot drives in a spiral (it always goes where its front points). Draw what happened.
5. Write down which feels more natural to drive, and why.

### Or try it in the simulator (no robot needed)

1. Open the project folder in VS Code and the terminal (Ctrl+backtick).
2. Run the copy command from step A.3 above.
3. Run this once (needs internet), then start the simulator:

```
py -m robotpy sync
py -m robotpy sim
```

4. In the simulator, drag a controller onto Joystick slot 0 and click Teleoperated. The robot moves on the Field widget. Close the window to quit.

The simulator cannot do the tape-measure or look-at-the-wheel steps; those need the real robot.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Test | Robot-relative result |
|---|---|
| Facing away, stick forward | |
| Facing sideways, stick forward | |
| Spin + forward | |
| Which was easier to drive? | |

## What you should see

The robot always drives relative to its own front, like a remote-control car: forward is wherever the front points.

If it does not:

- The robot drives field-relative: you are running a different robot.py. Check the copy command.

## The code to look at

```python
pad = self.controller                                            # a shorter name for the controller
self.drivetrain.driveWithController(pad, fieldRelative=False)    # sticks move it the way IT faces
```

- **fieldRelative=False** switches off field-relative driving. Everything else is the same as example 01.

## Key ideas

- **Field-relative (the default):** pushing forward always drives away from the driver, whichever way the robot faces. The gyro makes this possible. Most drivers find it much easier.
- **Robot-relative:** forward is the robot's front. Easy to understand, hard to drive once the robot has turned around.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change fieldRelative=False to fieldRelative=True. Deploy and repeat step 3 (turn the robot sideways, push forward). What changes?

<details>
<summary>Explain this in detail</summary>

The robot now drives away from you no matter which way it faces. Field-relative driving uses the gyro to turn the stick movement into movement relative to the field instead of the robot. This is why a swerve drive is easier to drive than a car.

</details>

### Exercise 2

Remove the fieldRelative argument completely, so the line reads self.drivetrain.driveWithController(pad). What does the robot do, and what does that tell you?

<details>
<summary>Explain this in detail</summary>

It drives field-relative, like True, so the default value is True. Example 01 calls driveWithController without that argument for the same reason. Setting it to False is the exception.

</details>

### Exercise 3

Keep fieldRelative=False and press Start while driving (it does nothing in this file). Add a line self.controller.start().onTrue(self.drivetrain.resetHeading()) and test whether resetting the heading changes how robot-relative driving feels.

<details>
<summary>Explain this in detail</summary>

Nothing changes in robot-relative driving. resetHeading changes what the gyro calls 0, and robot-relative driving does not use the gyro for the sticks. Resetting the heading only matters for field-relative driving, and for turnTo. This shows which features depend on the gyro.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

# 36: Heading hold (keep facing the same way)

## What it does

Keep the robot facing the same way while it drives. No two wheels are exactly the same: one has more friction, or a tighter bearing. Driving "straight", those small differences slowly turn the robot. Heading hold fixes that: whenever the robot drives without being told to turn, the navX gyro keeps it facing the way it faced when the turning stopped. It's on by default (HEADING_HOLD in robot_settings.py); this example switches it off and on so you can see what it does.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- The practice carpet marked out (CARPET_LENGTH_M, CARPET_WIDTH_M in robot_settings.py), or a clear floor.
- Setup step 9 done: the gyro must work.

Equipment:

- A tape measure
- Masking tape
- A protractor or the gap method (setup step 9)
- A strip of thick carpet or a book to create a bump (optional)
- A pen and the table below

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\36_headinghold\robot.py robot.py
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

1. Put the robot in the middle of the practice carpet, facing the long way. Restart the robot code. Put a strip of tape on the floor along the robot's left side (80 cm long): the side line.
2. Enable in Autonomous. The robot drives forward 2 seconds (less on a short carpet) with heading hold OFF, waits 1 second, then drives back with heading hold ON. It prints how many degrees it turned during each drive.
3. Write down both printed numbers. Also measure the real angle after the first leg if you can: pause by disabling, or use the gap method on the tape.
4. To make the effect bigger: put a thin strip of carpet or a book under the wheels on one side, or gently push a front corner of the robot sideways while it drives. Run it again.
5. Enable in Teleoperated. Drive forward gently with the stick while heading hold is on (the default). Press A to switch heading hold off: the console prints "Heading hold OFF". Drive straight again. Press A to switch it on.
6. Test the difference: with it ON, push the robot's corner while it drives straight and notice how it fights back to the original direction. With it OFF, a push turns the robot and it stays turned.
7. Record the numbers each run.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Run | Heading hold OFF: turned (degrees) | Heading hold ON: turned (degrees) |
|---|---|---|
| 1 (normal) | | |
| 2 (bump under one side) | | |
| 3 (push on a corner) | | |

## What you should see

With heading hold ON the robot turns less than with it OFF (close to 0 degrees). The difference is small on a well-built robot and large when something pulls it off line.

If it does not:

- Both are about 0: the robot is very straight, so create a disturbance (step 4).
- The robot wobbles with hold on: the gyro is noisy or the position PID is not tuned (setup steps 9 and 11).

## The code to look at

```python
dt.headingHold = not dt.headingHold                            # not True = False, not False = True
```

```python
turned = (now - self.startHeading + 180.0) % 360.0 - 180.0     # the change, -180 to 180
```

```python
commands2.InstantCommand(lambda: self.startLeg(False)),    # 1. hold OFF
dt.driveFor(seconds, forward=0.25),                        # 2. drive forward 2 s
commands2.InstantCommand(self.endLeg),                     # 3. how much did it turn?
```

- **drivetrain.headingHold** is True or False: heading hold on or off. It starts as HEADING_HOLD from robot_settings.py, and code can change it any time.
- **not** flips True to False and False to True.
- **The angle math** ((now - start + 180) % 360 - 180) gives the change between two headings from -180 to 180, so going from 179 to -179 degrees counts as +2, not -358.
- **InstantCommand** runs one function once, so it can sit between the drives in a SequentialCommandGroup.

## Key ideas

- **Feedback again.** Heading hold uses the same heading PID as turnTo (example 13), tuned by setup step 11: the gyro measures how far the robot has turned off, and the code turns it back, faster the farther off it is (never faster than 70 degrees per second).
- **It lets go when you steer.** The moment the turn stick (or code) asks to turn, heading hold stops. When the turning stops, it waits until the robot has stopped rotating, then holds that new direction.
- **Not when standing still.** It only corrects while the robot is driving, so the wheels don't twitch while it sits.
- **PathPlanner does its own.** Paths from the PathPlanner app control the heading themselves, so heading hold isn't used there.
- **It needs a good gyro.** A navX that drifts makes heading hold slowly turn the robot to follow the drift. Setup step 9 (00_09_gyrocheck) checks for that.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Swap the order of the two legs: change startLeg(False) to startLeg(True) in step 1, and startLeg(True) to startLeg(False) in step 5. Predict which leg now turns more, and run it with the same bump under one side.

<details>
<summary>Explain this in detail</summary>

The first leg now has the hold ON and turns little; the second has it OFF and turns more. Compare to the earlier run: the leg that turns less is always the one with hold ON, not the first one or the forward one. This swap proves the difference is caused by heading hold, not by the direction of driving.

</details>

### Exercise 2

Change forward=0.25 to forward=0.5 (both drive lines, and carpet.fitSeconds). Predict how the OFF number changes, and run it with the bump.

<details>
<summary>Explain this in detail</summary>

The OFF leg turns more, since the same unevenness has a bigger effect at higher speed and the robot covers the stretch faster than the wheels can fully settle. The ON leg changes much less. Heading hold gives more help the more the robot is disturbed.

</details>

### Exercise 3

Change robot_settings.HEADING_HOLD in the restoreHold line: replace self.drivetrain.headingHold = robot_settings.HEADING_HOLD with self.drivetrain.headingHold = False. After the auto, drive in Teleoperated. What is different?

<details>
<summary>Explain this in detail</summary>

After the auto the robot's heading hold is OFF for the rest of the session, so it drifts when driven straight. Normally the example puts it back to the value in robot_settings.py. Leaving a setting changed after a test is a classic bug: always restore what you changed.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

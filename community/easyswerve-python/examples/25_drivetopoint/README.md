# 25: Drive to a spot by itself

## What it does

Hold A and the robot drives itself to a spot on the field, steering around obstacles. Let go and the driver is back in control.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- A big clear floor, about 6 m by 5 m (or a real field). The robot drives 2 m ahead and 4 m to its left from where it starts.
- An Xbox controller in slot 0.
- Setup steps 9, 10 and 11 done (gyro, wheel size, position PID).

Equipment:

- A long tape measure (5 m or more)
- Masking tape
- A phone to take a photo of the start and end

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\25_drivetopoint\robot.py robot.py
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

1. Understand the numbers first: the robot starts every program run thinking it is at x = 0, y = 0, facing 0 degrees (the start of the field map, the corner of the blue alliance wall). The command driveTo(2.0, 4.0, 0) means "go to x = 2 m, y = 4 m on that map, and face 0 degrees". x points the way the robot faced at startup and y points to its left. So from the start, the robot should end 2 m ahead and 4 m to the left of where it began. (With cameras on a real field, the robot knows its true field position instead.)
2. Restart the robot code with the robot at your start mark, facing the way you want x to point. Mark the start with tape at the center of the robot.
3. Mark the target spot on the floor with tape: from the start mark measure 2.0 m ahead and 4.0 m to the left, using the tape measure with a right angle between the two measurements.
4. Clear the path. Someone has a hand on Enter.
5. Enable in Teleoperated and hold A. The robot drives itself to the target and stops. Let go of A to cancel at any time.
6. When it stops, measure from the target mark to the center of the robot (left-right and forward-back errors), and the heading error with the gap method. If the robot stopped early, did you let go of A?
7. Repeat three times, going back to the start and restarting the code each time.

### Or try it in the simulator (no robot needed)

1. Open the project folder in VS Code and the terminal (Ctrl+backtick).
2. Run the copy command from step A.3 above.
3. Run this once (needs internet), then start the simulator:

```
py -m robotpy sync
py -m robotpy sim
```

4. In the simulator, click Teleoperated, drag a controller to slot 0, and hold A. The Field widget shows the robot driving to (2, 4). The robot moves on the Field widget. Close the window to quit.

The simulator cannot do the tape-measure or look-at-the-wheel steps; those need the real robot.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Run | Ahead of start (m) | Left of start (m) | Error from target (cm) | Heading error (degrees) |
|---|---|---|---|---|
| 1 | | | | |
| 2 | | | | |
| 3 | | | | |

## What you should see

The robot drives to about 2 m ahead and 4 m left of its start and stops within about 10 cm, facing the way it started.

If it does not:

- Nothing happens: the robot may think it is in a spot the path map does not allow (the corner of the field map). Try the simulator to see the planned path.
- It goes to the wrong place: the start was not where the robot thinks it is. Restart the code at the start mark every time.
- It stops partway: you let go of A, or it was disabled.

## The code to look at

```python
goTo = self.autos.driveTo(2.0, 4.0, 0)                      # a command: drive to x=2, y=4, facing 0
self.controller.a().whileTrue(goTo)                         # hold A: drive there by itself
```

- **driveTo(2.0, 4.0, 0)**: go to 2 m by 4 m from the blue alliance corner, facing 0 degrees (away from the blue wall).
- **whileTrue**: the trip only continues while A is held. Letting go cancels it.

## Key ideas

- **Pathfinding.** PathPlanner plans a route from wherever the robot is, around the obstacles in deploy/pathplanner/navgrid.json.
- **Planned at the moment you press.** The route depends on where the robot is right then.
- **This needs to know where the robot is on the field.** Wheels and gyro alone drift a little; cameras (docs/VISION.md) keep it accurate on a real field.
- **Tuned, not guessed.** While it drives, PathPlanner's PID compares where the robot is with where the path says it should be and corrects. Its P, I and D are the position and heading gains from setup step 11 (00_11_autotuneposition). PathPlanner reads them when the robot code starts, so restart the code (or deploy) after tuning.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change the target to goTo = self.autos.driveTo(1.0, 2.0, 90). Predict where the robot ends and which way it faces, then run it.

<details>
<summary>Explain this in detail</summary>

The robot ends 1 m ahead and 2 m to the left of its start, and faces 90 degrees (left). The three numbers are x, y and heading: x and y in meters from the field's corner, and heading in degrees counterclockwise from 0.

</details>

### Exercise 2

Change the last number from 0 to 180 (driveTo(2.0, 4.0, 180)). The position stays the same. Predict how the robot's trip differs, then run it.

<details>
<summary>Explain this in detail</summary>

It goes to the same spot, but arrives facing backward (180 degrees). On the way it turns around. Swerve can move in any direction while turning, so the heading is independent of the path.

</details>

### Exercise 3

Add a second button for another spot. After the first button line add: self.controller.b().whileTrue(self.autos.driveTo(1.0, 1.0, 0)). Which spot is nearer? Test both.

<details>
<summary>Explain this in detail</summary>

A drives to (2, 4) and B drives to (1, 1). B is nearer to the start (about 1.4 m away), A about 4.5 m. Each button can hold a different command. The routes are planned when you press, from wherever the robot is.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

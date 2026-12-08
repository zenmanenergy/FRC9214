# 17: Run an auto from the PathPlanner app

## What it does

Run an auto that was drawn in the PathPlanner app, by its name.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- The practice carpet marked out, with its size typed into CARPET_LENGTH_M and CARPET_WIDTH_M in robot_settings.py (or CARPET_LENGTH_M = None on a big open floor).
- Setup steps 9, 10 and 11 done (gyro, wheel size and the position PID), because PathPlanner depends on all three. The PathPlanner app is optional for just running the examples; Day 3 of the root README.md explains how to install it.

Equipment:

- A tape measure with millimeters
- Masking tape
- A phone stopwatch
- A pen and the table below

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\17_pathplannerauto\robot.py robot.py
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

1. Put the robot at one end of the practice carpet, facing the long way, centered side to side, with the back bumper about 20 cm from the edge (measure the 20 cm). The PathPlanner autos here are 1.2 m long and reset the robot's position to the start of the path, so where you place the robot is where the path starts. Restart the robot code first so the heading is 0.
2. Put a thin strip of masking tape on the floor at the center of the front bumper's front edge (the start mark), and a strip along the robot's left side (the side line), at least 80 cm long.
3. The auto named "Drive Forward" is saved in deploy/pathplanner/autos. It follows the path "Drive Forward", which goes 1.2 m straight ahead (from x = 2.0 m to x = 3.2 m on the field map). Predict: the robot drives 1.2 m forward in a straight line.
4. Enable in Autonomous.
5. Disable. Measure the distance from the start mark to the front bumper's edge to the millimeter, and the sideways drift (gap between the side line and the robot's side, front and back).
6. Run it three times, putting the robot back on the marks each time, and record.
7. If you have the PathPlanner app: open this project folder in it, open the Drive Forward path, and look at its end point. Does the length in the app match what you measured?

### Or try it in the simulator (no robot needed)

1. Open the project folder in VS Code and the terminal (Ctrl+backtick).
2. Run the copy command from step A.3 above.
3. Run this once (needs internet), then start the simulator:

```
py -m robotpy sync
py -m robotpy sim
```

4. In the simulator window click Autonomous under Robot State. The Field widget shows the path the robot follows. The robot moves on the Field widget. Close the window to quit.

The simulator cannot do the tape-measure or look-at-the-wheel steps; those need the real robot.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Run | Predicted (m) | Measured forward (m) | Sideways drift (cm) | Heading change (degrees) |
|---|---|---|---|---|
| 1 | 1.2 | | | |
| 2 | 1.2 | | | |
| 3 | 1.2 | | | |

## What you should see

The robot drives about 1.2 m straight ahead and stops within a few centimeters of the path's end. The console may print Hello from auto! only for the other auto (Test S-Curve).

If it does not:

- It drives a different distance: check WHEEL_DIAMETER_M (setup step 10).
- The auto does nothing: check the name in the code matches the file name in deploy/pathplanner/autos exactly, and that you deployed (the PathPlanner files deploy with the code).

## The code to look at

```python
self.autos = Autos(self.drivetrain)                         # autos drawn in the PathPlanner app
```

```python
return self.autos.auto("Drive Forward")                     # The name as it appears in the PathPlanner app
```

- **Autos(self.drivetrain)** connects PathPlanner to the drivetrain.
- **self.autos.auto("Drive Forward")** builds the auto saved as deploy/pathplanner/autos/Drive Forward.auto.

## Key ideas

- **Drawing instead of coding.** PathPlanner lets you draw smooth curved paths on a picture of the field. The robot follows them using its position sensors.
- **Paths and autos.** A path is one drawn line. An auto is a list of steps: paths, waits, commands.
- **Autos start by setting the position.** "Reset Odom" (on by default) tells the robot it's at the start of the first path. On the real robot, you place it there.
- **Field coordinates.** Positions are meters from the blue alliance corner of the field.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change the name in self.autos.auto("Drive Forward") to "Test S-Curve". Deploy and run it. What is different about the path, and what is printed in the console?

<details>
<summary>Explain this in detail</summary>

The robot drives a gentle S-shaped curve, ending 1.2 m ahead with a small sideways shift on the way, and prints Hello from auto! at the end. The name you give auto() is the file name of an auto saved in deploy/pathplanner/autos, without .auto. The Test S-Curve auto has two steps: the S-Curve path, then a Named Command called printHello, which runs the print command that example registered in robotInit.

</details>

### Exercise 2

Change the name to a misspelling, for example "Drive Forwrd". Deploy and run it. What happens, and where do you look to find out why?

<details>
<summary>Explain this in detail</summary>

The auto cannot be built because no file has that name. The robot code prints an error in the console (look in the Driver Station messages or the terminal) and the robot does not move. Names are matched exactly, including capital letters and spaces, so a typo means a missing file. Read the error first: it usually names the thing it could not find.

</details>

### Exercise 3

Remove the three lines that make and register the printHello command (hello = ... and self.autos.addCommand(...)), then run the auto named Test S-Curve. What do you see?

<details>
<summary>Explain this in detail</summary>

The robot still drives the path, but the PathPlanner auto has a Named Command step called printHello that nobody registered, so the code reports that the command does not exist (and does nothing at that step). The app only stores names, and the code supplies what the names do. If the code does not provide a name, the step has nothing to run.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

# 20: Named commands in PathPlanner autos

## What it does

Let autos drawn in the PathPlanner app run your own commands, by name.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- The practice carpet marked out, with its size typed into CARPET_LENGTH_M and CARPET_WIDTH_M in robot_settings.py (or CARPET_LENGTH_M = None on a big open floor).
- Setup steps 9, 10 and 11 done (gyro, wheel size and the position PID), because PathPlanner depends on all three. The PathPlanner app is optional for just running the examples; Day 3 of the root README.md explains how to install it.
- The PathPlanner app installed, with this project folder open (it is needed for exercises 1 and 2).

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
copy examples\20_namedcommands\robot.py robot.py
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
3. Open the PathPlanner app and open this project folder. Under Autos, open "Test S-Curve". It has two steps: the S-Curve path, then a Named Command block with the name printHello. Look at it and write down the name exactly as you see it.
4. Enable in Autonomous. Watch the robot and the console at the same time. The robot drives the S-curve, and then "Hello from auto!" prints.
5. Disable. Measure the distance and offset as in example 18.
6. Note when the message printed: at the start, in the middle, or after the robot stopped? Write it down.
7. Run it twice more.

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

| Run | Forward (m) | Hello printed when? (before / during / after the path) |
|---|---|---|
| 1 | | |
| 2 | | |
| 3 | | |

## What you should see

The robot drives the S-curve and then the console prints Hello from auto!.

If it does not:

- No message prints: the name in the app and the name in addCommand do not match exactly. Check capital letters.
- The app shows no autos: you opened the wrong folder. Open the project folder that contains deploy/pathplanner.

## The code to look at

```python
hello = commands2.PrintCommand("Hello from auto!")          # a command that prints a message
self.autos.addCommand("printHello", hello)                  # autos can run it by this name
lock = self.drivetrain.lockWheels().withTimeout(1.0)        # lock the wheels for 1 second
self.autos.addCommand("lockWheels", lock)                   # autos can run it by this name
```

- **addCommand(name, command)** connects a name typed in the PathPlanner app to a real command in code.
- The Test S-Curve auto has a Named Command block called printHello at the end.

## Key ideas

- **The app doesn't know your robot's code.** It only stores names. This is how a drawn auto runs an intake, a shooter, anything.
- **Names must match exactly**, including capital letters.
- **Register in robotInit**, before autonomous starts.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

In the PathPlanner app, add a Named Command block called lockWheels at the end of the Test S-Curve auto. Save, deploy, and run. What happens at the end of the auto? How long does it last?

<details>
<summary>Explain this in detail</summary>

The wheels turn into an X at the end of the path and hold for 1 second. The code in robot.py registers lockWheels with a one second timeout, so the command ends after a second. The app stores only the name, and the code decides what happens.

</details>

### Exercise 2

In the app, change the name in the block to lockwheels (lowercase w). Save, deploy, and run. What happens? Fix it again.

<details>
<summary>Explain this in detail</summary>

The name no longer matches the registered name, so the step does nothing and the console reports that the named command was not found. Names are matched exactly, including capitals. Fix it by typing it the same as in the code.

</details>

### Exercise 3

In robot.py change the name: self.autos.addCommand("printHello", hello) to self.autos.addCommand("sayHi", hello). Without changing the app, run Test S-Curve. What happens?

<details>
<summary>Explain this in detail</summary>

The auto looks for a command named printHello, which no longer exists, so nothing is printed and the console reports the missing name. To make it work, rename the block in the app to sayHi too. The name is a contract between two programs: the app and the code must agree.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

# 16: Pick an auto on the dashboard

## What it does

Show a drop-down list of autos on the dashboard, so the drive team picks one before each match without changing code.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- The practice carpet marked out, with its size typed into CARPET_LENGTH_M and CARPET_WIDTH_M in robot_settings.py (or CARPET_LENGTH_M = None on a big open floor).
- The dashboard (Elastic: in VS Code's WPILib tools or installed with the WPILib suite), connected to the robot or the simulator.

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
copy examples\16_autochooser\robot.py robot.py
```

   This replaces your robot.py with this example's. Your robot_settings.py is not touched. To put the starting robot back later, run copy examples\01_basic\robot.py robot.py.
4. Turn the robot on and wait about one minute. Connect the laptop to the robot's Wi-Fi (its name starts with your team number), or plug a USB cable from the laptop into the roboRIO.
5. Open the Driver Station. The Communications light and the Robot Code light should be green.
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

1. Put the robot in the middle of the practice carpet, facing the long way. Restart the robot code (deploy again, or turn the robot off and on) so the robot's heading starts at 0 in this direction.
2. Open Elastic and connect it to the robot (or localhost for the simulator). Add a widget: under the list of sources find SmartDashboard, then Auto, and drag it onto a tab. A combo box appears with three choices: Drive forward, Spin, Do nothing.
3. Choose "Drive forward". Enable in Autonomous: the robot drives forward 2 s. Disable. Measure the distance from the start mark.
4. Choose "Spin". Enable in Autonomous: it spins in place. Measure the angle.
5. Choose "Do nothing". Enable in Autonomous: the robot stays still. Write down what you saw.
6. Change the choice while disabled, then enable. The robot always runs whatever was chosen at the moment you enabled.

### Or try it in the simulator (no robot needed)

1. Open the project folder in VS Code and the terminal (Ctrl+backtick).
2. Run the copy command from step A.3 above.
3. Run this once (needs internet), then start the simulator:

```
py -m robotpy sync
py -m robotpy sim
```

4. In the simulator window click Autonomous under Robot State. Open Elastic and connect it to localhost to see the chooser. The robot moves on the Field widget. Close the window to quit.

The simulator cannot do the tape-measure or look-at-the-wheel steps; those need the real robot.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Choice | What the robot did | Measured (m or degrees) |
|---|---|---|
| Drive forward | | |
| Spin | | |
| Do nothing | | |

## What you should see

The robot does what the selected item says. Do nothing makes no movement at all.

If it does not:

- The combo box does not appear: Elastic is not connected, or you did not add the widget. Check the connection indicator.
- The robot does the first auto even if you choose another: the choice was made after enabling. Choose first, then enable.

## The code to look at

```python
self.chooser = wpilib.SendableChooser()                     # a list of autos shown on the dashboard
forward = self.driveForward                                 # the function that builds this auto
self.chooser.setDefaultOption("Drive forward", forward)     # picked unless you choose another
self.chooser.addOption("Spin", self.spin)                   # another choice: name, function
self.chooser.addOption("Do nothing", self.doNothing)        # and another
wpilib.SmartDashboard.putData("Auto", self.chooser)         # show it on the dashboard as "Auto"
```

```python
buildAuto = self.chooser.getSelected()                      # the function for the auto that was picked
return buildAuto()                                          # call it: it builds the auto
```

```python
def driveForward(self):                                         # builds the "Drive forward" auto
    seconds = carpet.fitSeconds(2.0, forward=0.25)              # 2 s, or less to stay on the carpet
    return self.drivetrain.driveFor(seconds, forward=0.25)      # 2 s forward
```

- **SendableChooser** is the drop-down list. setDefaultOption is the choice if nobody picks; addOption adds more.
- **Each option is a function** (self.driveForward, without parentheses), not a command. makeAuto calls the chosen function to build a fresh command.
- **putData("Auto", ...)** puts the list on the dashboard under the name Auto.

## Key ideas

- **Functions as values.** self.driveForward (no parentheses) is the function itself; self.driveForward() calls it. The chooser stores functions and calls them later.
- **Why build fresh?** A command can only run once at a time, and building it when autonomous starts means it always starts clean.
- **Do nothing is a real option.** Returning None means no auto, and makeAuto handles that.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Add a new choice. First add this method inside the class:

```python
def strafe(self):
    seconds = carpet.fitSeconds(2.0, left=0.25)
    return self.drivetrain.driveFor(seconds, left=0.25)
```

Then in robotInit add self.chooser.addOption("Strafe", self.strafe). Deploy and check the dashboard.

<details>
<summary>Explain this in detail</summary>

A fourth entry named Strafe appears. addOption gives the text shown on the dashboard and the function to call when it is chosen. Note that you give the function itself (self.strafe), not the result of calling it (self.strafe()): the chooser stores the function, and makeAuto calls it when autonomous begins, so the auto is built when you enable.

If you wrote self.strafe() the code would build the command immediately and give the chooser something that is not a function, and the call later would fail.

</details>

### Exercise 2

Change the default: swap which option uses setDefaultOption and which uses addOption, so that "Do nothing" is the default. Deploy and restart. What does the dashboard show before you choose anything?

<details>
<summary>Explain this in detail</summary>

"Do nothing" is selected when the robot code starts. The default is a safety choice: if nobody picks an auto, the robot does the default. A common competition habit is to make the default the safest option.

</details>

### Exercise 3

Change the label "Spin" to "Spin (3 s)" without changing the function. Deploy. Does the robot behave differently? What did you change?

<details>
<summary>Explain this in detail</summary>

The robot does the same thing. Only the label on the dashboard changed. The label is just text for people, and the function is what runs. Choose names that tell the drive team what the robot will do, since they read the list in a match.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

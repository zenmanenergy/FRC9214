# 31: An intake mechanism

## What it does

A mechanism written properly, as a subsystem: an Intake class with commands it can do. Buttons use it in teleop, and the auto drives while the intake runs.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- The practice carpet marked out, with its size typed into CARPET_LENGTH_M and CARPET_WIDTH_M in robot_settings.py (or CARPET_LENGTH_M = None on a big open floor).
- A motor on a SPARK MAX for the intake with CAN ID 20 (or change INTAKE_CAN_ID in robot.py), free to spin.
- An Xbox controller in slot 0.

Equipment:

- A tape measure with millimeters
- Masking tape
- A phone stopwatch
- A pen and the table below
- A game piece or a ball to test with (optional)

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\31_intake\robot.py robot.py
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

1. Make sure the intake motor can spin freely and its CAN ID matches INTAKE_CAN_ID.
2. Enable in Teleoperated. Hold A: the console prints "intake on" and the motor pulls in. Release: it prints "intake off". Hold B: "intake reversing" and the motor spits out. Write down the direction of each.
3. If it spins the wrong way for your mechanism, make INTAKE_SPEED negative (then the buttons swap) or flip the motor's inverted setting in REV Hardware Client.
4. Test the auto. Put the robot in the middle of the practice carpet, facing the long way. Restart the robot code (deploy again, or turn the robot off and on) so the robot's heading starts at 0 in this direction.
5. Put a thin strip of masking tape on the floor exactly under the center of the front bumper's front edge (the start mark). Put a second strip along the robot's left side, parallel to the robot, at least 60 cm long (the side line).
6. Enable in Autonomous. The robot drives forward for 2 seconds (less on a short carpet) with the intake running the whole time, and the intake stops when the driving stops. Watch and listen.
7. Disable. Measure the distance from the start mark.
8. Run it three times and record.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Test | Result |
|---|---|
| A: console says / direction | |
| B: console says / direction | |
| Auto: distance driven (m) | |
| Auto: did the intake stop when the robot stopped? | |

## What you should see

A pulls in, B pushes out, the console prints a message each time, and in the auto the intake runs while driving and stops when the drive ends.

If it does not:

- The intake keeps running after the auto: the group type matters (see exercise 3).
- The console prints but the motor does not move: check the CAN ID.

## The code to look at

```python
class Intake(commands2.Subsystem):                                         # a one-motor intake: a subsystem of its own
```

```python
def runIn(self) -> commands2.Command:                                  # a command: pull in while it runs
    return commands2.StartEndCommand(self.start, self.stop, self)      # start() at the start, stop() at the end
```

```python
seconds = carpet.fitSeconds(2.0, forward=0.2)                      # 2 s, or less to stay on the carpet
return commands2.ParallelDeadlineGroup(                            # run these at the same time, until the FIRST ends:
    self.drivetrain.driveFor(seconds, forward=0.2),                # the deadline: drive forward 2 s
    self.intake.runIn(),                                           # runs alongside, stops when the drive ends
)
```

- **class Intake(commands2.Subsystem)** makes the intake a subsystem: one part of the robot, with its motor inside.
- **runIn and runOut** are methods that build commands. The rest of the code asks the intake for a command instead of touching its motor.
- **The self at the end of StartEndCommand** says this command requires the intake. If another intake command starts, this one is stopped first.
- **ParallelDeadlineGroup** runs commands at the same time. The first one is the deadline: when the drive finishes, the intake is stopped.

## Key ideas

- **Subsystems** keep each mechanism's code in one place, and requirements stop two commands from fighting over the same motor (the problem from 30).
- **Running things in parallel.** Real autos often drive and run a mechanism at the same time, for example picking up a game piece on the way.
- **This is how the drivetrain works too.** Drivetrain is a subsystem, and driveFor and turnTo are its commands.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change INTAKE_SPEED = 0.6 to INTAKE_SPEED = 0.3. Deploy and hold A. What changes in the sound and the motor? Does "intake on" still print?

<details>
<summary>Explain this in detail</summary>

The motor spins slower, at 30 percent power, and the message still prints. The speed is a constant at the top of the file so you can change one number and it applies everywhere it is used: start, reverse and the auto. Constants make tuning easy.

</details>

### Exercise 2

Swap the button commands: change self.intake.runIn() to self.intake.runOut() on A, and runOut() to runIn() on B. What changes? Why do you think the subsystem uses methods named runIn and runOut instead of buttons?

<details>
<summary>Explain this in detail</summary>

A now spits out and B pulls in. The Intake class does not know about buttons: it only knows how to run in and out. robot.py decides which button does which. This separation lets you change the controls without touching the mechanism code.

</details>

### Exercise 3

In makeAuto replace commands2.ParallelDeadlineGroup( with commands2.ParallelCommandGroup(. Run the auto. What changes when the robot stops driving?

<details>
<summary>Explain this in detail</summary>

The robot stops, but the intake keeps running, and the auto does not end until you disable. A ParallelCommandGroup ends only when ALL commands have finished, and runIn never finishes on its own. A ParallelDeadlineGroup ends when the first command (the deadline, the driving) finishes and stops the rest. Use the group type that matches what should end the whole action.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

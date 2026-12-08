# 30: Spin a motor with a button

## What it does

The simplest mechanism: one motor on a SPARK MAX. Hold A to spin it one way, B the other.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- A spare NEO motor on a SPARK MAX that is wired to the CAN bus and free to spin (not attached to anything that can be damaged), with its CAN ID set to 20 (REV Hardware Client, over USB). Or change MOTOR_CAN_ID in robot.py to its ID, which must be different from the drivetrain's IDs.
- An Xbox controller in slot 0.

Equipment:

- A tachometer or phone stopwatch to measure motor speed (optional)
- A strip of tape on the motor shaft to count turns

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\30_motor\robot.py robot.py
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

1. Make sure the motor can spin freely and nothing is touching it. Confirm its CAN ID in REV Hardware Client and write it down; it must match MOTOR_CAN_ID in robot.py and be different from the 8 drive and steering IDs.
2. Put a small piece of tape on the motor's shaft so you can see it turn.
3. Enable in Teleoperated. Hold A: the motor spins at half power in one direction. Release: it stops.
4. Hold B: it spins the other way. Record which direction (as seen from the shaft end) A causes.
5. Measure the speed: hold A for 10 seconds and count shaft turns with the tape, or use a tachometer. A NEO at 50 percent power with no load turns about 2,800 rpm (about 47 turns a second), so counting by eye is not possible: record the sound or use a tachometer, or lower the power with exercise 1.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Test | What I saw |
|---|---|
| CAN ID of the motor | |
| A: direction (clockwise / counterclockwise from the shaft end) | |
| B: direction | |
| Motor stops when I let go? | |

## What you should see

A spins the motor one way, B the other, and the motor stops when the button is released.

If it does not:

- Nothing spins: the SPARK MAX CAN ID does not match MOTOR_CAN_ID, or it is not powered.
- It spins the wrong way for your mechanism: swap the signs of 0.5 and -0.5, or set the SPARK MAX's inverted option in REV Hardware Client.

## The code to look at

```python
MOTOR_CAN_ID = 20                                                   # change to your motor's CAN ID
```

```python
kind = SparkMax.MotorType.kBrushless                        # NEO motors are brushless
self.motor = SparkMax(MOTOR_CAN_ID, kind)                   # the SPARK MAX with that CAN ID
```

```python
self.controller.a().whileTrue(                              # hold A to run this command:
    commands2.StartEndCommand(                              # one thing at the start, another at the end:
        lambda: self.motor.set(0.5),                        # start (A pressed): 50 % power forward
        lambda: self.motor.set(0),                          # end (A let go): stop
    )
)
```

- **SparkMax(CAN ID, brushless)** connects to one motor controller. Each SPARK MAX on the robot has its own CAN ID, set in REV Hardware Client.
- **motor.set(0.5)** runs the motor at half power. -0.5 is half power backward, 0 stops it.
- **StartEndCommand** (from 27) starts the motor when A is pressed and stops it when A is let go.
- **MOTOR_CAN_ID at the top** is a constant: a named number that's easy to find and change.

## Key ideas

- **Every mechanism starts here:** a motor, and commands that run it.
- **Always stop what you start.** The end part of StartEndCommand makes sure the motor never keeps running after you let go.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change lambda: self.motor.set(0.5) to lambda: self.motor.set(0.2). Deploy and hold A. Predict the difference, then listen and observe.

<details>
<summary>Explain this in detail</summary>

The motor spins slower and quieter, at about 20 percent power. set takes a number from -1 to 1: the fraction of full power. At very low power it may not move at all, because the motor has to overcome friction first.

</details>

### Exercise 2

Swap the buttons: change a() to x() and b() to y(). Test. Why is it a good idea to separate the buttons for a mechanism from the ones that drive the robot?

<details>
<summary>Explain this in detail</summary>

The motor now answers to X and Y. It is useful to put mechanism controls on buttons that do not conflict with the drive buttons. Pick buttons that are easy to reach while driving.

</details>

### Exercise 3

Add a one-second pulse on X: self.controller.x().onTrue(commands2.StartEndCommand(lambda: self.motor.set(0.5), lambda: self.motor.set(0)).withTimeout(1.0)). Press X once. What happens?

<details>
<summary>Explain this in detail</summary>

The motor spins for exactly 1 second and stops, even though you only tapped the button. withTimeout ends the command after the time, and StartEndCommand runs the stop function at the end. Pulses like this are how a mechanism does a timed action, like feeding a game piece.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

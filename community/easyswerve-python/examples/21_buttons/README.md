# 21: More buttons

## What it does

Connect several controller buttons to commands.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- An Xbox controller plugged into the laptop and shown in the Driver Station's USB tab in slot 0.

Equipment:

- Masking tape
- A phone or a clipboard to write down what each button did

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\21_buttons\robot.py robot.py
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

1. Put the robot on the floor with 1 m clear around it. Restart the robot code so heading is 0 and the robot faces away from you (the driver), the way it would on a field.
2. Enable in Teleoperated. Drive around gently with the sticks.
3. Test each button and write down what you saw:
   - A (press once while driving): the robot stops.
   - X (hold): the wheels make an X and the robot resists pushing. Release: it drives again.
   - Y (press): the robot turns to face away from the driver (heading 0).
   - B (press): the robot turns to face the driver (heading 180).
   - Start (press): resets the heading (whatever way the robot faces becomes forward).
4. Check that Y and B really face the right ways: with the robot near you, press Y and look at the front of the robot: it should face away from you. Press B: it should turn all the way to face you. Measure the angle error with the gap method if you want (setup step 9).
5. Test Start: turn the robot by hand to face sideways, press Start, then push the stick forward. The robot should drive the way it faces.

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

| Button | What it did | Right? |
|---|---|---|
| A | | |
| X (held) | | |
| Y | | |
| B | | |
| Start, then stick forward | | |

## What you should see

Every button does what its comment says. Y faces away from you, B faces you, and Start redefines forward.

If it does not:

- The robot turns the wrong way for Y or B: the gyro direction is wrong (setup step 9).
- A button does nothing: check the controller is in slot 0 and the lights in the Driver Station are green.

## The code to look at

```python
self.controller.a().onTrue(self.drivetrain.stop())          # A (press): stop the wheels
lock = self.drivetrain.lockWheels()                         # a command: wheels in an X
self.controller.x().whileTrue(lock)                         # X (hold): runs while held
```

- **onTrue** starts the command once when the button is pressed. It keeps running until it finishes, even if you let go.
- **whileTrue** runs the command while the button is held and stops it when you let go.
- **Y and B use turnTo**, so pressing them turns the robot to face a direction.

## Key ideas

- **Only one command uses the drivetrain at a time.** Pressing X interrupts driving with the sticks. When the X command ends, stick driving comes back automatically.
- **Pick onTrue or whileTrue by what the command does.** Something that should happen once (turn to face): onTrue. Something that should last as long as you hold (lock): whileTrue.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Swap the angles: change turnTo(0) on Y to turnTo(90) and turnTo(180) on B to turnTo(-90). Predict what each button does now, then try them.

<details>
<summary>Explain this in detail</summary>

Y now turns the robot to face left and B turns it to face right. turnTo takes any angle: 0 is away from the driver, positive is counterclockwise (left) and negative is clockwise (right). The buttons are just a way to pick which angle to ask for.

</details>

### Exercise 2

Change self.controller.x().whileTrue(lock) to self.controller.x().toggleOnTrue(lock). Predict how it behaves, then try it.

<details>
<summary>Explain this in detail</summary>

Press X once and the wheels lock and stay locked; press X again to unlock. whileTrue runs the command only while the button is held, and toggleOnTrue turns it on and off with each press. Which is better depends on whether the driver should have to keep a finger on the button.

</details>

### Exercise 3

Change self.controller.a().onTrue(self.drivetrain.stop()) to self.controller.a().whileTrue(self.drivetrain.stop()). While holding A, try to drive with the sticks. What happens?

<details>
<summary>Explain this in detail</summary>

While A is held the robot will not move, even if you push the sticks, because the stop command is using the drivetrain. A command that holds the drivetrain takes priority over the default drive command. With onTrue, stop is a quick tap that only briefly interrupts driving.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

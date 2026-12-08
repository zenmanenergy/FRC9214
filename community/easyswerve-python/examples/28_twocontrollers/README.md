# 28: Driver and operator

## What it does

Use two controllers: the driver drives, and an operator runs everything else.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- Two Xbox controllers plugged into the laptop. In the Driver Station USB tab, the driver's is in slot 0 and the operator's in slot 1 (drag them to reorder).

Equipment:

- A friend or partner to be the operator

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\28_twocontrollers\robot.py robot.py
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

1. Plug in both controllers. In the Driver Station USB tab, drag the driver's controller to slot 0 and the operator's to slot 1. Press a button on each: the slot's indicator lights up.
2. Enable in Teleoperated.
3. The driver (slot 0) drives with the sticks. Check the operator's sticks do nothing.
4. The operator holds X (slot 1): the wheels lock. Check the driver's X does not.
5. The operator presses Start: the robot's heading resets. Test that driving changes after the reset.
6. Swap who is who: change the slots in the USB tab and see what happens.

### Or try it in the simulator (no robot needed)

1. Open the project folder in VS Code and the terminal (Ctrl+backtick).
2. Run the copy command from step A.3 above.
3. Run this once (needs internet), then start the simulator:

```
py -m robotpy sync
py -m robotpy sim
```

4. In the simulator, drag controllers onto Joystick slots 0 and 1. The robot moves on the Field widget. Close the window to quit.

The simulator cannot do the tape-measure or look-at-the-wheel steps; those need the real robot.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Test | Result |
|---|---|
| Driver sticks drive | |
| Operator sticks drive | |
| Operator X locks wheels | |
| Driver X locks wheels | |
| Operator Start resets heading | |

## What you should see

Driving is on the driver's controller, and lock and reset are on the operator's controller.

If it does not:

- The wrong person controls the robot: the controllers are in the wrong slots in the USB tab.

## The code to look at

```python
self.operator = CommandXboxController(1)                     # a second controller, in USB slot 1
self.operator.x().whileTrue(self.drivetrain.lockWheels())    # operator X (hold): lock the wheels
```

- **CommandXboxController(1)** is the controller in Driver Station slot 1. The driver's is slot 0 (CONTROLLER_PORT in robot_settings.py).
- The operator's buttons are set up the same way as the driver's.

## Key ideas

- **Splitting jobs.** In matches, one person driving and another running mechanisms is common: each can focus on one thing.
- **Slot numbers** come from the order in the Driver Station's USB tab.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change CommandXboxController(1) to CommandXboxController(2). Deploy. What happens to the operator's buttons? How do you get them back without changing the code?

<details>
<summary>Explain this in detail</summary>

The operator's buttons stop working because nothing is in slot 2. Drag the operator's controller to slot 2 in the Driver Station USB tab and they work again. The number in the code is the slot, and the USB tab decides which physical controller is in each slot.

</details>

### Exercise 2

Add a line: self.operator.y().onTrue(self.drivetrain.turnTo(0)). Test that Y on the operator's controller turns the robot, and Y on the driver's does not.

<details>
<summary>Explain this in detail</summary>

Only the operator's Y runs turnTo(0). The same button on the other controller is a different object, self.controller versus self.operator, so they do not interfere.

</details>

### Exercise 3

Move the lock to the driver by changing self.operator.x() to self.controller.x(). Test it. Which is better for a real match, and why?

<details>
<summary>Explain this in detail</summary>

Now the driver's X locks. It might be better for the driver, who is the one watching the robot and knows when it needs to resist being pushed. Dividing jobs between two people is a design choice: give each person controls that match what they see.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

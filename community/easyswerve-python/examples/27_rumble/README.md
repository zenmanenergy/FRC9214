# 27: Make the controller rumble

## What it does

Make the controller vibrate while B is held.

## Before you start

You need:

- The robot's wiring and sizes entered in robot_settings.py (setup step 0), and the wheels pointing and driving the right way (setup steps 1 to 6). If you have not done the setup steps, do them first, or use the simulator instead of the real robot.
- A laptop with VS Code, Python and RobotPy, and the Driver Station (the steps below explain how to use them).
- An Xbox controller in slot 0 that has rumble motors (wired Xbox controllers do).

Equipment:

- A phone stopwatch (optional)

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\27_rumble\robot.py robot.py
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

1. Put the robot where it can sit. Enable in Teleoperated.
2. Hold B. The controller should rumble at full strength. Release B: it stops. Write what you felt.
3. Test it several times: press B quickly, then hold for 2 seconds.
4. Confirm the robot still drives with the sticks while the controller rumbles.

### Or try it in the simulator (no robot needed)

1. Open the project folder in VS Code and the terminal (Ctrl+backtick).
2. Run the copy command from step A.3 above.
3. Run this once (needs internet), then start the simulator:

```
py -m robotpy sync
py -m robotpy sim
```

4. The simulator cannot rumble a real controller; try this on the robot. The robot moves on the Field widget. Close the window to quit.

The simulator cannot do the tape-measure or look-at-the-wheel steps; those need the real robot.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Test | What I felt |
|---|---|
| Hold B | |
| Release B | |
| Quick taps | |

## What you should see

The controller shakes as long as B is held, and stops the moment you let go.

If it does not:

- No rumble: the controller may not support it (some do not), or Driver Station is not controlling it. Try another controller.

## The code to look at

```python
self.controller.b().whileTrue(                              # hold B to run this command:
    commands2.StartEndCommand(                              # does one thing at start, another at end
        lambda: self.rumble(1.0),                           # start: full rumble
        lambda: self.rumble(0.0),                           # end (B let go): rumble off
    )
)
```

- **StartEndCommand(start, end)** runs start when the command begins and end when it stops. Here: rumble on, rumble off.
- **lambda:** makes a small function in place. The command calls it later; without lambda, self.rumble(1.0) would run once, right now. rumble() (above makeAuto) does the actual shaking with setRumble.
- **1.0** is full strength; 0.0 is off.

## Key ideas

- **Commands don't have to use the drivetrain.** This one doesn't, so it doesn't interrupt driving: you can rumble and drive at the same time.
- **lambda** shows up a lot in robot code: it's how you hand an action to a command to do later.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Change self.rumble(1.0) to self.rumble(0.3). Predict the difference you will feel, then try it.

<details>
<summary>Explain this in detail</summary>

The rumble is gentler. The number is the strength: 0 is off and 1 is full. A gentler rumble is a better signal during driving, so it does not distract the driver.

</details>

### Exercise 2

Change kBothRumble to kLeftRumble. Hold B again. What do you feel?

<details>
<summary>Explain this in detail</summary>

Only the left side of the controller rumbles. RumbleType has kLeftRumble, kRightRumble and kBothRumble. Different sides can mean different things, for example left side for "game piece in the intake" and right side for "aimed at the target".

</details>

### Exercise 3

Change self.controller.b() to self.controller.a(). Deploy. Which button rumbles now? Add your own second rumble on X with a different strength by copying the whole whileTrue block.

<details>
<summary>Explain this in detail</summary>

A rumbles and B does not. The second block on X rumbles with the strength you chose. Each button only needs two lines of binding code, and the same rumble function is reused with different amounts.

</details>

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

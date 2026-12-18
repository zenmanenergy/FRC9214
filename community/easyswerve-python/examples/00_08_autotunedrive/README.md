# Setup step 8: Tune the drive motors

## What it does

Tunes the drive motors. A wheel's speed depends on voltage in a simple, steady way, so instead of Ziegler-Nichols the robot measures that relationship (feedforward): kS, the volts it takes just to get moving, and kV, the volts for each meter per second. Then it adds a small P to fix what's left. The robot drives itself forward and back, as far as the practice carpet allows (up to 2 m), and saves the result.

## Before you start

You need:

- Setup steps 0 to 7 done. The steering must be tuned and all four drive wheels must roll forward (step 6).
- The practice carpet marked out and its size entered in robot_settings.py (CARPET_LENGTH_M and CARPET_WIDTH_M), or a large clear floor (set CARPET_LENGTH_M = None).
- A charged battery.

Equipment:

- Masking tape for a start line and an end area
- A tape measure
- A pen and the table below

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\00_08_autotunedrive\robot.py robot.py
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

1. Put the robot at one end of the carpet, facing the long way, centered side to side, with the back bumper about 20 cm from the edge. Measure the 20 cm with the tape measure, and put a tape line on the floor at the back bumper so you can put it back in the same spot.
2. Check the space ahead: it drives forward and back as far as the carpet allows (up to 2 m), and coasts about 30 cm at each end. Clear everything from the path.
3. Someone stands at the laptop with a hand on Enter (disable). Space bar is the emergency stop.
4. In the Driver Station click Test (not Autonomous), then Enable. It takes about 15 seconds. The robot drives forward and back a few times, slowly then faster.
5. If you disable during the run, nothing is saved. Let it finish if you can.
6. Read the console. For each wheel it prints kS (volts to start moving), kV (volts per meter per second), kA, and how well the model fits (R2; 1.0 is perfect). Write them in the table.
7. The results are saved automatically.
8. Compare the four wheels' kS and kV. They should be nearly equal. A wheel with a much bigger kS has more friction: turn it by hand with the robot off and compare how it feels.
9. Look at the dashboard: Autotune/ has more buttons, including one that tunes the steering (P only).
10. After the run, measure where the robot ended up and write down how far from the start line it is (it drives out and back, so it should end close to where it began).

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Wheel | kS (V) | kV (V per m/s) | R2 (1.0 is perfect) |
|---|---|---|---|
| FL | | | |
| FR | | | |
| RL | | | |
| RR | | | |

Distance from the start line at the end of the run: ______ cm

## What you should see

All four wheels give similar kS and kV (kV is usually about 2.0 to 2.8 volts per meter per second), and R2 is close to 1.0. The robot ends close to where it started.

If it does not:

- Nothing happens when you enable: you are not in Test mode. Click Test in the Driver Station, then Enable.
- One wheel has a very different kV or a low R2: it is slipping, dragging or has a loose coupling. Check it before you trust the result.
- The robot stopped partway: someone disabled it, or there was a brownout. Nothing was saved: run it again with a charged battery.
- Grinding sounds while it drives: first read the line Steering gains in use that the code prints. If I is above about 20 or D is above 0.01, the steering is buzzing and the four wheels fight each other, which ruins the drive measurements. Disable, press Autotune/Reset to defaults on the dashboard, restart, and run again.
- A wheel says FAILED: model not physical, or a line says steady-state fit, kA not measurable: the wheels respond within one 20 ms loop (a time constant around 12 ms), too fast for the full model to measure its inertia (kA) from 20 ms samples. The code now falls back to a steady-state fit that still gives good kS and kV, and assumes a 12 ms response for kA (it prints a note). If one wheel still fails and the other three fit, the code uses the three and warns you which wheel to check. If three or more fail, nothing is changed. Then check, in this order: steering buzzing or wheels not straight (see the bullet above); a wheel off the floor; a drive motor inverted or a loose encoder wire.

## The code to look at

```python
self.tuneCommand = self.drivetrain.autotuner.driveCommand()            # the drive tuning command
commands2.CommandScheduler.getInstance().schedule(self.tuneCommand)    # start it
```

- **testInit** runs when the robot is enabled in Test mode. Autotune only runs in Test mode, so it can't start by accident in a match.
- **autotuner.driveCommand()** is the same as the dashboard's "Autotune/2 Drive" button. It runs voltage ramps and steps, fits the motor model, and saves the gains.
- **The report** in the console shows kS, kV and kA for each wheel and how well the model fits (R2 = 1.0 is perfect).

## Key ideas

- **Feedforward does most of the work.** If you know it takes 2.5 V per m/s, you can just send 2.5 V for 1 m/s: no waiting for an error to build up. P only cleans up what the model misses.
- **Why not Ziegler-Nichols here?** It tunes the feedback part only. A speed loop with good feedforward needs very little feedback, and making a drive wheel oscillate on purpose means the robot lurching around the floor.
- **Four wheels, one model.** All four should give about the same kS and kV. One that's very different has friction the others don't.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

Compare your four kS values. Predict which module has the most friction. Then test your prediction: with the robot off, turn each wheel by hand and rank them by how hard they are to turn.

<details>
<summary>Explain this in detail</summary>

The wheel with the largest kS needs the most voltage just to start moving, so it has the most friction. If your hand ranking matches the kS ranking, you have shown that the numbers measure something real. kS is friction measured in volts.

If the numbers and your hand disagree, one of the measurements is wrong: re-run the tuning, or look at the wheel more carefully (a dirty tread, a loose bolt, a gear that drags).

</details>

### Exercise 2

Use your measured kV to predict the voltage needed for 1.0 m/s, using volts = kS + kV x speed. Then check it: run setup step 6 with TEST_VOLTS set to your predicted voltage and see whether the printed top speed is near 1.0 m/s.

<details>
<summary>Explain this in detail</summary>

If kS = 0.1 V and kV = 2.5 V per m/s, then for 1.0 m/s you need 0.1 + 2.5 x 1.0 = 2.6 V. The measured speed should be close to 1.0. The prediction will not be perfect, because friction changes with speed and the wheels are not loaded the same on blocks as on the floor.

This is feedforward: using a model to compute the right voltage directly, rather than waiting for an error to build up. The tuning step finds the model so the robot can do this.

</details>

### Exercise 3

In robot_settings.py change MAX_SPEED_MPS from 1.5 to 3.0 (and put it back afterward). Which numbers from this step change, and which do not?

<details>
<summary>Explain this in detail</summary>

The tuning results (kS, kV) do not change, because they describe the motors, not your speed limit. MAX_SPEED_MPS only limits how fast the code lets the robot go. What changes is what a stick position or a speed fraction means: forward=0.25 would be 0.75 m/s instead of 0.375 m/s.

The model tells you the voltage needed for any speed; the speed limit tells the code which speeds are allowed. They are separate on purpose.

</details>

Next: [00_09_gyrocheck](../00_09_gyrocheck/README.md)

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

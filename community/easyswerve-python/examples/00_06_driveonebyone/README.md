# Setup step 6: Run each drive motor by itself

## What it does

Checks every drive motor's direction and that all four run in sync. It points every wheel straight ahead, spins ONE wheel at a low fixed voltage (no PID), and reports how far and how fast its encoder says it went. Positive voltage should roll the wheel forward. Then all four spin together: at the same voltage they should all reach about the same speed.

## Before you start

You need:

- Setup steps 0 to 5 done. The wheels must point straight ahead for this test (step 4 zeroing), and the steering must work (step 5).
- An Xbox controller in slot 0, or use Autonomous.
- A charged battery.

Equipment:

- A robot stand or blocks, wheels off the floor
- A small piece of tape (put on the top of each tire to see it roll)
- A pen and the table below

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\00_06_driveonebyone\robot.py robot.py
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

1. Put the robot on blocks so all four wheels are in the air and can spin freely.
2. Put a small piece of tape on the tread of each wheel so you can see which way it rolls.
3. Enable in Teleoperated. Hold A (front left), B (front right), X (rear left), or Y (rear right) for one wheel. The wheel straightens, then spins at a low fixed voltage for 1.5 seconds.
4. WATCH the wheel. Standing at the side of the robot, the wheel should roll FORWARD: the top of the wheel moves toward the front of the robot, and the part touching the ground would move backward. Write F (forward) or B (backward) in the table BEFORE reading the console.
5. Read the console. It prints how far the wheel rolled (meters) and its top speed (meters per second). Write them in the table. At 1.5 volts, the speed should be about 0.5 m/s.
6. Test the other three wheels the same way.
7. Hold the right bumper: all four spin together. The console compares speeds. If the slowest wheel is more than 15 percent slower than the fastest, it prints a warning. Write the four speeds down.
8. If a wheel rolled backward, flip drive_motor_bottom (True to False, or False to True) for that module in robot_settings.py, deploy, and test that wheel again.
9. If one wheel is much slower, turn it by hand with the robot off. A wheel that is hard to turn, or makes grinding noises, has a problem: check the bevel gears, the wheel bolt, and anything rubbing.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Module | Direction I saw (F or B) | Rolled distance (m) | Top speed (m/s) | Matches the other three within 15 percent? |
|---|---|---|---|---|
| FL | | | | |
| FR | | | | |
| RL | | | | |
| RR | | | | |

## What you should see

All four wheels roll forward, and at the same voltage they all reach nearly the same speed (within a few percent of each other). At 1.5 V about 0.5 m/s.

If it does not:

- A wheel rolls backward: flip drive_motor_bottom for that module. The encoder cannot tell you, because flipping the setting flips both the motor and its encoder together. Only your eyes can see it.
- One wheel is much slower: friction. Spin it by hand and compare with the other wheels.
- A wheel does nothing: check its SPARK MAX is on and the CAN ID matches (setup step 1).

## The code to look at

```python
straight = commands2.RunCommand(self.straighten, self.drivetrain)    # point all wheels ahead...
return commands2.SequentialCommandGroup(                             # these run one after another:
    straight.withTimeout(0.5),                                       # 1. ...for half a second
```

```python
module.spinWheel(TEST_VOLTS)                                     # fixed volts, no PID
fastest = max(self.topSpeed[name], module.wheelSpeed())          # the bigger of the two
self.topSpeed[name] = fastest                                    # keep the fastest speed seen
```

```python
if fastest > 0 and (fastest - slowest) / fastest > 0.15:         # over 15 % slower?
```

- **A SequentialCommandGroup** runs commands one after another: first straighten the wheels for 0.5 s, then spin.
- **spinWheel(volts)** runs the drive motor at a fixed voltage with no PID. **wheelSpeed()** is the encoder's speed in m/s.
- **topSpeed** keeps the fastest speed seen, using max() every loop.
- **15 %**: if the slowest wheel is more than 15 % slower than the fastest at the same voltage, something is dragging.

## Key ideas

- **The encoder can't tell you the direction is wrong.** Flipping drive_motor_bottom flips the motor and its encoder together, so the encoder always counts up for positive volts. Only your eyes can see that the wheel rolled backwards.
- **Same voltage, same speed.** Four identical motors at the same voltage should spin at the same speed. If one doesn't, the PID will push it harder all match long, and the robot pulls to one side.
- **Open loop first.** Test motors without PID before tuning PID: PID can hide a mechanical problem by working harder.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

In robot.py change TEST_VOLTS = 1.5 to TEST_VOLTS = 3.0. Deploy and test one wheel. Predict how much faster it spins. Compare your measured speed with the one at 1.5 V.

<details>
<summary>Explain this in detail</summary>

Speed is roughly proportional to voltage once the wheel is moving, so 3.0 V gives close to double the speed (about 1.0 m/s instead of 0.5). It is slightly less than exactly double because some of the voltage goes to overcoming friction (kS) before the wheel moves at all. The relationship is: volts = kS + kV x speed.

The tuning step (setup step 8) measures both kS and kV by driving the wheel at many voltages. This exercise is a two-point version of the same experiment.

</details>

### Exercise 2

In makeAuto, change WaitCommand(0.5) to WaitCommand(0.0) and deploy. Enable in Autonomous. What do you notice about the wheels between tests?

<details>
<summary>Explain this in detail</summary>

With no pause, the next wheel starts testing immediately after the previous one stops. The previous wheel may still be spinning down, so you might see two wheels moving at once, and the readings can overlap. The half-second pause lets each wheel come to a stop first.

Lesson: tests run one after another need a settle time, or the second test starts with the system in a different state than the first.

</details>

### Exercise 3

Change TEST_SECONDS = 1.5 to TEST_SECONDS = 0.5 and test one wheel. Compare the distance it rolled and the top speed with the 1.5 second run.

<details>
<summary>Explain this in detail</summary>

The distance is about three times shorter (distance is speed times time), but the top speed should be similar, as long as the wheel had time to speed up. With only 0.5 seconds the wheel may not reach its final speed, so the top speed may also be a bit lower.

Speed and distance measure different things. The top speed is only reached once the wheel finishes accelerating, so a very short test can hide it.

</details>

Next: [00_07_zieglernichols](../00_07_zieglernichols/README.md)

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

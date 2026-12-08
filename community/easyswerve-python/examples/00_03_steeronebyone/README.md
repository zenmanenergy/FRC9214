# Setup step 3: Run each steering motor by itself

## What it does

The step that fixes wheels that fight each other or point the wrong way. It turns ONE module's steering motor at a low fixed voltage (no PID) and compares what two sensors saw: the motor's own sensor inside the NEO, and the Through Bore Encoder. Positive voltage should turn the wheel counterclockwise and both should count up. If they disagree, the wheel fights itself in normal driving; the console tells you which setting to change.

## Before you start

You need:

- Setup steps 0, 1 and 2 done: robot_settings.py filled in, every device shows OK in the check-up, and each steering encoder is on the right DIO port (step 2).
- An Xbox controller plugged into the laptop (the Driver Station's USB tab shows it in slot 0), or use Autonomous with no controller.
- A charged battery.

Equipment:

- A robot stand or blocks, so all four wheels are off the floor
- A pen and the table below

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\00_03_steeronebyone\robot.py robot.py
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

1. Put the robot on blocks so the wheels hang in the air. Check by pushing gently on the frame: no wheel touches the floor.
2. In the Driver Station click Teleoperated, then Enable. Keep a hand on Enter.
3. For the first module, hold the A button for about one second (A = front left, B = front right, X = rear left, Y = rear right). The steering motor turns the wheel for 1 second at a low fixed voltage.
4. WATCH THE WHEEL while the button is held. Look straight down at the module from above and decide: did it turn counterclockwise or clockwise? Write your answer in the table BEFORE you read the console. Your eyes are the third sensor: the code cannot know which way is really counterclockwise.
5. Now read the console. It prints how far the motor's own sensor turned, how far the Through Bore Encoder turned, and either "Motor and encoder agree. LOOK at the wheel:" or "PROBLEM: motor and encoder DISAGREE". Write down what it said.
6. If they agree and the wheel turned counterclockwise: that module is correct.
7. If they agree but the wheel turned clockwise: the motor turns the wrong way. Set turn_motor_bottom to the opposite value (True to False, or False to True) in robot_settings.py for that module.
8. If they disagree: the console tells you what to flip. Follow its instructions (encoder_reversed or turn_motor_bottom) for that module. If it says to flip both, do both.
9. Change only one setting at a time, then deploy and test that same module again. Keep going until all four modules agree AND turn counterclockwise.
10. If you changed encoder_reversed or encoder_dio for any module, you must redo setup step 4 (zeroing) afterward.

You can also test all four in a row: enable in Autonomous and watch them go A, B, X, Y.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Module | Wheel turned (CCW or CW) as I SAW it | Console said (agree or DISAGREE) | Setting I changed | After the change: agree and CCW? |
|---|---|---|---|---|
| FL | | | | |
| FR | | | | |
| RL | | | | |
| RR | | | | |

## What you should see

For every module, the console says "Motor and encoder agree", and you saw the wheel turn counterclockwise (seen from above).

If it does not:

- The wheel does not turn at all: check the SPARK MAX for that steering motor is powered (its LED is on), the CAN ID is right (setup step 1), and the battery is charged.
- The wheel jerks or the number changes a lot between runs: the wheel may be binding. Turn the module by hand with the robot off and feel for a rough spot or something rubbing.
- Both a backwards motor and a backwards encoder look fine to the code. That is why you must watch the wheel yourself.

## The code to look at

```python
return commands2.FunctionalCommand(                               # a command built from 4 functions:
    lambda: self.startTest(name),                                 # 1. at the start
    lambda: module.spinSteering(TEST_VOLTS),                      # 2. every loop: fixed volts, no PID
    lambda interrupted: self.endTest(name),                       # 3. at the end
    lambda: False,                                                # 4. finished? (never: the timeout ends it)
    self.drivetrain,                                              # it uses the drivetrain
).withTimeout(TEST_SECONDS)                                       # stop after TEST_SECONDS
```

```python
if (motor > 0) == (mine > 0):                                     # 3. both turned the same way?
    print("  Motor and encoder agree. LOOK at the wheel:")
```

```python
print("  PROBLEM: motor and encoder DISAGREE")
print("  (this makes the wheel fight itself). LOOK:")
print("    counterclockwise -> encoder backwards:")
print(f"      flip encoder_reversed for {setting}")
print("    clockwise -> motor backwards:")
print(f"      flip turn_motor_bottom for {setting}")
```

- **spinSteering(volts)** runs the steering motor at a fixed voltage with no PID. It's the most direct test: volts in, movement out.
- **FunctionalCommand** takes four functions: start, every loop, end, and "am I finished?". withTimeout stops it after TEST_SECONDS.
- **AngleTracker** adds up the total turn of a reading that wraps around, so a turn past 360 degrees still counts right.
- **(motor > 0) == (mine > 0)** is True when both turned the same way (both positive or both negative).

## Key ideas

- **Two sensors must agree.** With the encoders on the roboRIO, the SPARK steers by the NEO's sensor and the code keeps resetting that sensor to the Through Bore Encoder's angle. If the two count in opposite directions, every reset pushes the wheel the wrong way: wheels that jitter, drift, or point wrong.
- **Your eyes are the third sensor.** The code can tell that two sensors disagree, but not which one is wrong. Only you can see which way the wheel really turned.
- **One change at a time.** Fix one setting, deploy, test that module again.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

In robot.py of this step change TEST_VOLTS = 1.0 to TEST_VOLTS = 0.5. Deploy and hold the button for one module. Predict: does the wheel still turn? Then try 0.3, 0.7 and 1.5, and write down the smallest voltage that makes the wheel move.

<details>
<summary>Explain this in detail</summary>

At low voltage the motor may not turn the wheel at all, because the motor has to overcome the steering friction first. The voltage where the wheel just starts to move is called kS in the tuning step (setup step 8 measures it for the drive motors). Higher voltage turns the wheel faster.

Open-loop means the motor gets a fixed voltage with no PID. Voltage in, speed out: more voltage is more speed, once friction is beaten. The test uses a low voltage so the wheel turns slowly enough for you to see which way.

</details>

### Exercise 2

Change TEST_SECONDS = 1.0 to TEST_SECONDS = 3.0 and run one module. Does the console total for the encoder go past 360? Does it still print a sensible number?

<details>
<summary>Explain this in detail</summary>

With 3 seconds the wheel may turn more than a full turn. The code uses a helper called AngleTracker that adds up changes, so a turn past 360 degrees still counts correctly (359 to 1 degree is counted as +2, not -358). So the total can be larger than 360 and still be right.

If instead the code just compared the start and end angle, a turn of 370 degrees would look like 10 degrees. Summing small changes is how you track a quantity that wraps around.

</details>

### Exercise 3

Find WaitCommand(0.5) in makeAuto (the pause between modules) and change it to WaitCommand(3.0). Enable in Autonomous and time the whole test. How much longer does it take, and how do you know the number of waits?

<details>
<summary>Explain this in detail</summary>

Autonomous tests the four modules one after another, with a pause after each. With 4 modules and a 3.0 second wait after each, the pauses add 12 seconds, compared with 2 seconds with 0.5. You can count it: each module has one test (TEST_SECONDS) plus one wait.

A SequentialCommandGroup runs its commands one at a time, so total time is the sum of all the parts. Whenever you chain commands, add up the times.

</details>

Next: [00_04_zerosteering](../00_04_zerosteering/README.md)

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

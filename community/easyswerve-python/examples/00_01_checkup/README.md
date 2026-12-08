# Setup step 1: Robot check-up

## What it does

The first thing to run on a new robot, before anything moves. It checks that the code can talk to every part of the drivetrain (all 8 SPARK MAXes, all 4 steering encoders, the navX gyro, the battery) and catches typing mistakes in robot_settings.py, like the same CAN ID used twice. Every line says OK or PROBLEM.

## Before you start

You need:

- robot_settings.py filled in (setup step 0). If the CAN IDs or sizes are still the example numbers, fix that first, or this check will tell you to.
- The robot powered on, with the roboRIO, all 8 SPARK MAXes, the four steering encoders and the navX connected.
- A laptop with VS Code, Python, RobotPy and the Driver Station. The deploy steps below explain how to use them.

Equipment:

- A charged battery
- A voltmeter is not needed: the code reads the battery voltage for you

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\00_01_checkup\robot.py robot.py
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

1. Leave the robot Disabled in the Driver Station. Nothing in this step moves, so you can do it with the robot on a table.
2. Watch the console (the terminal in VS Code, or the Messages area of the Driver Station). After about 3 seconds it prints every check as one line starting with OK or PROBLEM.
3. Write down every PROBLEM line in the table below.
4. Fix the first problem. Most are one of these:
   - A SPARK MAX that does not answer: the CAN ID in robot_settings.py does not match the number set in REV Hardware Client, or a CAN wire is loose. Check the wire first (tug lightly on each yellow and green wire at each SPARK MAX), then the number.
   - A steering encoder that does not respond: check its cable is pushed fully into the DIO port, and that encoder_dio matches the port number printed on the roboRIO.
   - The navX not connected: check it is seated on the MXP port (or its USB cable), and that GYRO in robot_settings.py says "mxp" or "usb" to match.
5. Deploy again (step A.6) and read the console again. It prints only changes after the first report: a "FIXED:" line means the problem went away, and a "NEW PROBLEM:" line means something just failed.
6. Test the check itself: with the robot on, unplug one steering encoder's cable, wait 3 seconds, read the line it prints, and plug it back in. Write down both lines.
7. Repeat until every line is OK. The line about steering zeros may stay a PROBLEM until setup step 4.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Check | Result (OK or PROBLEM) | What I changed to fix it |
|---|---|---|
| 8 SPARK MAXes answering | | |
| 4 steering encoders | | |
| navX gyro | | |
| Battery voltage (V) | | |
| Steering zeros (OK until step 4) | | |
| Line printed when I unplugged an encoder | | |

## What you should see

Every line begins with OK. The battery voltage is above about 12 V on a charged battery. When you unplug an encoder you see "NEW PROBLEM:" with that encoder named, and "FIXED:" when you plug it back in.

If it does not:

- Several modules all report PROBLEM: one mistake (a duplicated CAN ID, or a CAN wire broken early in the chain) can cause many lines. Fix the first line, deploy, and check again.
- Nothing prints at all: the Robot Code light in the Driver Station is red or the deploy failed. Run py -m robotpy deploy again and read the end of its output.

## The code to look at

```python
results = self.drivetrain.checkup()                                 # a list of (ok, message) pairs
problems = {withoutNumbers(t): t for ok, t in results if not ok}    # this check's problems
```

```python
for ok, text in results:                                            # repeat for each (ok, message)
    label = "OK      " if ok else "PROBLEM "                        # pick the label
    print("  " + label + " " + text)                                # e.g. "  OK       navX connected"
```

```python
for key, text in problems.items():                              # each problem now...
    if key not in self.lastResults:                             # ...that wasn't there before
        print("NEW PROBLEM: " + text)
for key, text in self.lastResults.items():                      # each problem before...
    if key not in problems:                                     # ...that is gone now
        print("FIXED: " + text)
```

- **checkup()** asks every part a question and returns a list of (ok, message) pairs: True or False, plus a sentence.
- **A list comprehension** (problems = [text for ok, text in results if not ok]) keeps only the messages whose ok is False.
- **robotPeriodic** runs 50 times a second in every mode, even disabled. The ifs make it wait 3 seconds after startup, then check only every 2 seconds.
- **Print once, then only changes.** The first check prints everything. After that it prints only NEW PROBLEM or FIXED lines, so the Driver Station's small console doesn't fill up with the same report. Unplug a cable and you'll see one line about it.
- **Nothing moves**: there is no controller, no driveWithController and no auto in this example.

## Key ideas

- **Check before you move.** Most 'the robot is broken' problems are a wrong number in the settings or a loose wire. Finding them while disabled is safe and fast.
- **Fix from the top.** One mistake can cause several PROBLEM lines (a duplicated CAN ID can make two SPARKs look missing), so fix the first, deploy, and check again.
- **A SPARK 'answering'** means it sends data on the CAN bus with the ID you gave it. If it doesn't, either the ID in robot_settings.py is wrong or the SPARK's real ID is (set it in REV Hardware Client).

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

In robot_settings.py give FRONT_LEFT and FRONT_RIGHT the same drive_can number. Deploy and read the check-up. Predict: how many PROBLEM lines will there be, and which parts will they name? Then undo it.

<details>
<summary>Explain this in detail</summary>

You will usually see more than one PROBLEM line, and they may name modules you did not touch. Two SPARK MAXes cannot both be reached at the same ID, so the code cannot tell which one is answering. This is why the README says to fix from the top: one mistake can look like several broken parts.

The settings report from setup step 0 would also have caught this typo before any hardware was needed. That is the idea of layers of checks: cheap checks first (the settings), then hardware checks (this step).

</details>

### Exercise 2

In robot.py of this step, find the line if now - self.startTime < 3.0 and change 3.0 to 0.2. Deploy, restart the robot code, and watch the first few seconds of output. What changes, and why is the wait there?

<details>
<summary>Explain this in detail</summary>

With only 0.2 seconds of waiting, the first check may run before the SPARK MAXes and encoders have started sending data, so you may see PROBLEM lines that vanish a moment later (and then FIXED lines). The 3 second wait gives every device time to boot, so the first report is the real one.

Lesson: a sensor can look broken simply because you asked too early. Good code gives hardware time to start before judging it.

</details>

### Exercise 3

Find the line if now - self.lastCheck < 2.0 and change 2.0 to 10.0. Unplug an encoder and time how long until the console says NEW PROBLEM. Then change it back to 2.0 and time it again.

<details>
<summary>Explain this in detail</summary>

With 10.0 the robot only checks once every 10 seconds, so you wait up to 10 seconds to hear about a new problem. With 2.0 it is up to 2 seconds. robotPeriodic runs 50 times a second, but the code uses the if statement to return early on every loop except one in a hundred, so the checking itself stays cheap.

Trade-off: checking more often finds problems faster but uses more of the roboRIO's time. A check every few seconds is plenty for something that only changes when a wire comes loose.

</details>

Next: [00_02_encodersbyhand](../00_02_encodersbyhand/README.md)

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

# Setup step 7: Tune the steering PID with Ziegler-Nichols

## What it does

Tunes the steering P, I and D by the Ziegler-Nichols "ultimate gain" method, automatically on all four modules. With only P, it makes small steering steps and raises P each time, until the wheel stops settling and keeps swinging by the same amount. That P is the ultimate gain Ku, and one swing back and forth takes Tu. Ziegler and Nichols' table turns Ku and Tu into P, I and D. It measures the steering before and after, and saves the new gains only if they're good.

## Before you start

You need:

- Setup steps 0 to 6 done. A backwards steering motor or encoder makes the wheel run away during this test, and the test will stop with an error.
- A charged battery (the test draws more current than normal).
- The robot on the floor on a clear patch (the wheels must carry the robot's weight, like in a match). The robot will not drive, but the wheels wiggle.

Equipment:

- Your phone camera or stopwatch (optional)
- A pen and the table below

## Steps

### A. Put this example's code on the robot

You do these every time you try an example.

1. Open the project folder in VS Code: File menu, Open Folder, pick the folder that contains robot_settings.py and robot.py.
2. Open the terminal inside VS Code: press Ctrl and the backtick key (the key above Tab).
3. Copy this example over your robot.py. Type this in the terminal and press Enter:

```
copy examples\00_07_zieglernichols\robot.py robot.py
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

1. Put the robot on the floor with the wheels carrying its weight. Clear space.
2. Check the battery: it should be above about 12.5 V. A weak battery changes the results.
3. In the Driver Station click Autonomous, then Enable. The wheels wiggle and buzz for about 20 seconds. The robot does not drive. Keep a hand on Enter.
4. Do not touch the robot while it runs. If anything looks wrong (a wheel runs away, strong grinding), disable.
5. Read the console when it finishes. For each module it prints Ku (the ultimate gain: the P where the wheel just keeps swinging) and Tu (how long one swing back and forth takes, in milliseconds). Write them in the table.
6. It then picks the touchiest module (smallest Ku), calculates P, I and D, and measures the steering before and after: overshoot (percent past the target) and settling time. Write these down.
7. The new gains are saved on the roboRIO only if they are clearly better: settled at least 10 percent quicker, and overshoot not more than 2 points higher than before (and under 25 percent). Otherwise the console says NOT saved and the old gains stay. "NOT saved" is a fine result: it means the gains you started with were already good.
8. Check by looking: run step 5 again (or press the D-pad left and right in that example) and watch the wheels turn. Do they turn quickly and stop without wobbling? Do they sound smoother or noisier than before?
9. Compare the four Ku values: they should be close to each other. One much smaller (see "Note: ... swings much sooner than the others") means that module has less friction or is binding differently: turn it by hand and compare.

## Write down

Use a notebook or a copy of this table. These numbers are your evidence that the step worked.

| Module | Ku | Tu (ms) | Notes |
|---|---|---|---|
| FL | | | |
| FR | | | |
| RL | | | |
| RR | | | |

| Result | Before | After |
|---|---|---|
| Overshoot (percent) | | |
| Settling time (s) | | |

Rule used (RULE): ______   New P: ____   I: ____   D: ____   Saved? yes / no

## What you should see

The console prints Ku and Tu for all four modules, then a line starting Rule "gentle P" with P and zeros for I and D (the I and D rules can make the wheels buzz). The "after" overshoot is smaller than the "before" overshoot, and the gains are saved.

If it does not:

- Deploy stops with ERROR: Your robot tests failed, aborting upload. Upload anyways? [y/n]: the test run before the upload found a bug. Read the FAILED lines. A line that says no attribute iZone was a real bug in older copies of the code (the fix is the name IZone in easyswerve/drivetrain/configs.py); update your files. You can type y to upload anyway, but the robot would crash the first time the new gains are applied.
- A module says "never kept oscillating": read the "last tries" lines it prints. If decay climbs toward 1.00 but P ran out, raise the maximum P (maxP in ZieglerNicholsTest). If there is no ringing at all, even at high P, the steering motor is current-limited: try ZieglerNicholsTest with currentLimitA=60, charge the battery, and check the module for binding.
- The wheels sound worse after the test and the Before and After lines show After with more overshoot or a slower settling time: the new P is too close to the edge where steering chatters (the sensor steps are about 0.4 degrees, so a high P keeps nudging back and forth). The code now refuses to save gains that are not better. If your copy saved them anyway, press Autotune/Reset to defaults and restart. A Tu that is nearly the same on all four modules (like 25 to 29 ms) is a clue that the swing is the control loop itself, not the wheel, so do not trust the Ku much.
- Only one module has no result: check that module for binding or a loose encoder or motor.
- Grinding or buzzing from the wheels after the test, even when the robot just sits enabled: the saved steering gains are too aggressive (an I of 100 or more, or a D that reacts to sensor noise). This happens when Tu is very short (under about 60 ms), because I = P / (0.5 x Tu) gets huge. Disable, open the dashboard and press Autotune/Reset to defaults, restart the robot code, and check the console line that starts [drive] gains. Then use RULE = "gentle P" (the default now): it keeps only P.
- The robot code disconnects or the Driver Station shows a brownout: the battery is too low or the wiring has a poor connection. Charge the battery and check the main power connections.

## The code to look at

```python
RULES = {                                                                     # Ziegler and Nichols' table. Columns:
    "P only":         (0.50,  None,  None),                                   # kP: P = kP x Ku
    "PI":             (0.45,  0.83,  None),                                   # ti: Ti = ti x Tu
    "PID (classic)":  (0.60,  0.50,  0.125),                                  # td: Td = td x Tu
    "some overshoot": (0.33,  0.50,  0.33),                                   # None = that part is not used
    "no overshoot":   (0.20,  0.50,  0.33),
}
RULE = "no overshoot"                                                         # which row to use; try the others!
```

```python
limit = min(found, key=lambda r: r.ku)                                # the module that swings first (smallest Ku)
ku, tu = limit.ku, limit.tu                                           # all 4 share gains, so use its Ku and Tu
```

```python
kP, ti, td = RULES[RULE]                                              # the chosen row of the table
p = kP * ku                                                           # P = kP x Ku
i = p / (ti * tu) if ti else 0.0                                      # I = P / Ti   (0 if not used)
d = p * (td * tu) if td else 0.0                                      # D = P x Td   (0 if not used)
```

```python
self.addPeriodic(self.sampleSteering, 0.005)                          # also run sampleSteering every 5 ms
```

- **ZieglerNicholsTest** (in easyswerve/tuning/zieglernichols.py) does steps 1 and 2: it raises P (by 56 % per try while nothing swings yet, then 25 %) and calls useResults with each module's Ku and Tu when it's done. It lets the steering motors draw 40 A during the test (normally 20 A) and puts the limit back afterwards.
- **The table** is the whole Ziegler-Nichols method: P is a fraction of Ku; the I and D times (Ti and Td) are fractions of Tu. I = P / Ti and D = P x Td.
- **min(found, key=...)** picks the module that starts swinging at the lowest P. The four modules share one set of gains, so the touchiest one decides.
- **addPeriodic(..., 0.005)** runs a function every 5 ms, besides the normal 20 ms loop. The swings take only about 40 ms, too fast to see at 20 ms.
- **SteeringStepCheck** steers every wheel 45 degrees back and forth and measures overshoot (how far past the target, in % of the step) and settling time.

## If a module says "never kept oscillating"

The console prints the last few tries of every module that gave no result: P, whether the wheel rang, and how fast the ringing died out (decay: 1.00 means the swings stay the same size. A module counts as swinging once the decay reaches 0.90, because a wheel that is already pushing as hard as the motor allows cannot swing bigger, so the decay may creep up toward 1.00 and never reach it). Read them:

- **Decay climbing toward 0.9 but P ran out**: Ku is above the highest P tried (MAX_P in zieglernichols.py, 150). Raise maxP in ZieglerNicholsTest.
- **Decay hovering around 0.7 to 0.9 and never getting there**: the module is close but the swings are noisy. Use the best P in the list as a rough Ku, or run the test again with the battery fully charged.
- **Decay stuck low, or no ringing at all, even at high P**: the steering motor is power-limited, not P-limited. The test already raises the limit to 40 A; try ZieglerNicholsTest(dt, onDone=..., currentLimitA=60). Charge the battery first, and look for binding or a stiff wheel (friction hides the swing).
- **Only one module has no result**: check that module for binding or a loose encoder or motor.

## Key ideas

- **Why the ultimate gain?** At Ku the loop is right on the edge between settling and swinging. Ziegler and Nichols found that backing off from that edge by fixed fractions gives good gains for many machines, without knowing anything else about them.
- **The rows trade speed for calm.** The classic PID row is fast but overshoots; "no overshoot" backs off much further. For steering, overshoot means wheels that wiggle every time they turn.
- **It runs on the SPARK's own loop.** The SPARK runs its steering PID every 1 ms, much faster than robot.py's 20 ms loop, so the test sets P on the SPARK and only watches from the roboRIO.
- **Saved for every startup.** The new gains go into a file on the roboRIO, like autotune's, and are loaded each time the robot turns on.

## Change the code

Work in pairs. For each exercise:

1. Read the task, then write down what you think will happen. Say why.
2. Compare your prediction with your partner's. If you disagree, good: that is the point.
3. Make the change, deploy (step A.6), and run it. Watch and measure.
4. Only then open "Explain this in detail" and compare it with what you saw.

After each exercise, put the line back the way it was (or copy the example's robot.py again) before starting the next.

### Exercise 1

In robot.py find RULE = "gentle P". First write down Ku and Tu from your run. Work out the "PID (classic)" gains by hand from the RULES table, then change RULE to "PID (classic)", deploy, and run again. Do the numbers the code prints match yours? Which rule has the lowest overshoot?

<details>
<summary>Explain this in detail</summary>

For the classic row the table gives kP = 0.60, ti = 0.50, td = 0.125. So P = 0.60 x Ku, I = P / (0.50 x Tu), and D = P x (0.125 x Tu). The code prints the same numbers, which proves you understand the table.

The "no overshoot" row has the smallest P (0.20 x Ku) and the lowest overshoot, but it is also the slowest to arrive. The classic PID is faster but overshoots more. For steering, overshoot means wheels that wiggle every time they turn, which is why this example uses the gentle row by default.

</details>

### Exercise 2

Change RULE to "PI" and run the test again. Predict first: will the wheels settle as well as with the "no overshoot" rule? Watch the before and after results.

<details>
<summary>Explain this in detail</summary>

The "PI" row has no D term (D is None, so it is 0). D is what calms the response by reacting to how fast the error is changing, so without it the wheel overshoots more and may ring for longer. The after overshoot is likely worse, and if it is above 25 percent the gains are not saved.

I keeps pushing as long as there is any error, which can make the wheel swing past the target. D is the term that damps those swings. The three terms each do a different job: P pushes toward the target, I removes the leftover error, D reduces overshoot.

</details>

### Exercise 3

Change GOOD_OVERSHOOT_PCT = 25.0 to 5.0 and run the test with the "PID (classic)" rule. Do the gains still get saved?

<details>
<summary>Explain this in detail</summary>

GOOD_OVERSHOOT_PCT is the gate: new gains are saved only if the measured overshoot is at or below it. With the classic rule the overshoot is likely above 5 percent, so the code prints that the gains were not good enough and keeps the old ones.

This is a safety check built into the code: tuning should never leave you with a worse robot than you started with. Raising or lowering the gate changes how picky the code is.

</details>

Next: [00_08_autotunedrive](../00_08_autotunedrive/README.md)

To go back to the starting robot, run this in the VS Code terminal, then deploy again: copy examples\01_basic\robot.py robot.py

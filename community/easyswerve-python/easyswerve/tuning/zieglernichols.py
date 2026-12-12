"""
Ziegler-Nichols steering tuning (the "ultimate gain" method), run on the
SPARK MAXes' own 1 ms steering loops.

The classic recipe, done automatically for all four modules at once:
  1. Use only P (I = D = 0).
  2. Make a small steering step and watch the wheel settle.
  3. Raise P a little and repeat, until the wheel no longer settles but keeps
     oscillating back and forth by the same amount. That P is the ultimate
     gain Ku; the time for one back-and-forth is the ultimate period Tu.
  4. Ziegler and Nichols' table turns Ku and Tu into P, I and D
     (examples/00_07_zieglernichols does this step, so you can see it).

The oscillations are fast (tens of milliseconds), so while the test runs each
SPARK sends its steering angle every 5 ms and the robot code reads it every
5 ms (robot.py calls sample() with addPeriodic). In the simulator, physics.py
records the 5 ms readings instead.

Run it with the wheels on the floor, so the steering feels the same load it
will in a match. The robot doesn't drive; the wheels only wiggle.

While the test runs, the steering motors are allowed 40 A instead of 20 A. At
20 A the SPARK cuts the power as soon as P is big enough to matter (a 2 degree
step at P = 12 already asks for full power, and full power is far more than
20 A), so the wheel is power-limited, not P-limited, and never swings freely:
the test then reports "never kept oscillating" even though the real Ku is
modest. Each module goes back to its normal limit when the test ends.
"""

import dataclasses
import math
import typing

import commands2
import wpilib

TAU = 2 * math.pi

TEST_CURRENT_LIMIT_A = 40  # steering current limit while the test runs (normally 20)
# A wheel that is pushing as hard as the motor and the current limit allow cannot swing
# BIGGER with more P: its swings just stop shrinking, so the decay climbs toward 1.0 but
# may never reach it (real wheels showed 0.93 to 0.99 at every P from 85 to 150). So a
# trial counts as "keeps swinging" once each half swing is at least this fraction of the
# one before. Ku is the P where the decay crosses this line, which is a little below the
# true Ku, so the gains it leads to are a little gentler. Safe side.
SUSTAINED_DECAY = 0.9
MAX_P = 150.0  # stop raising P here (duty cycle per radian). Ku is ~10-50 on a typical module.


@dataclasses.dataclass
class Trial:
    p: float  # the P tried (duty cycle per radian)
    decay: typing.Optional[float]  # amplitude ratio per half swing; None = no swing
    swingDeg: float  # size of the first overshoot, degrees
    periodS: typing.Optional[float]


@dataclasses.dataclass
class ModuleResult:
    name: str
    ku: typing.Optional[float] = None  # ultimate gain, duty cycle per radian
    tu: typing.Optional[float] = None  # ultimate period, seconds
    trials: typing.List[Trial] = dataclasses.field(default_factory=list)
    problem: str = ""


def _swings(times, errors, minSwingRad):
    """Split the error after the first overshoot into swings (between zero
    crossings). Returns (peak sizes, peak times) of the complete swings."""
    sign0 = math.copysign(1.0, errors[0]) if errors and errors[0] != 0 else 1.0
    # first crossing: the wheel has gone past the target
    start = None
    for i, e in enumerate(errors):
        if e * sign0 < 0:
            start = i
            break
    if start is None:
        return [], []
    peaks, peakTimes = [], []
    segSign = math.copysign(1.0, errors[start])
    best, bestT = 0.0, times[start]
    for i in range(start, len(errors)):
        e = errors[i]
        if e * segSign < 0:  # crossed again: this swing is complete
            peaks.append(best)
            peakTimes.append(bestT)
            segSign = -segSign
            best, bestT = 0.0, times[i]
        if abs(e) > best:
            best, bestT = abs(e), times[i]
    # Stop at the first swing smaller than the sensor can really see. (Dropping
    # small swings from the middle instead would leave gaps, and the period
    # worked out from the first and last peak would be wrong.)
    keepP, keepT = [], []
    for pk, t in zip(peaks, peakTimes):
        if pk < minSwingRad:
            break
        keepP.append(pk)
        keepT.append(t)
    return keepP, keepT


def analyzeStep(times, readings, target, minSwingDeg=0.3) -> Trial:
    """How one step response swings: decay ratio per half swing and period."""
    errors = [target - x for x in readings]
    peaks, peakTimes = _swings(times, errors, math.radians(minSwingDeg))
    if len(peaks) < 3:
        return Trial(p=0.0, decay=None, swingDeg=math.degrees(peaks[0]) if peaks else 0.0, periodS=None)
    # The first overshoot depends on the size of the step, not on the loop. A
    # wheel that settles into a steady swing after a big first overshoot would
    # look like it is "dying out" if the first peak were included, so judge
    # the decay from the swings after it when there are enough of them.
    first = 1 if len(peaks) >= 4 else 0
    use, useT = peaks[first:], peakTimes[first:]
    n = len(use) - 1
    decay = (use[-1] / use[0]) ** (1.0 / n)
    # a whole period = two half swings
    period = 2.0 * (useT[-1] - useT[0]) / n
    return Trial(p=0.0, decay=decay, swingDeg=math.degrees(peaks[0]), periodS=period)


def growthFor(decay: typing.Optional[float], growth: float) -> float:
    """How much to raise P after a trial: bigger steps while the wheel is
    still settling at once (nothing to measure yet), small ones near the edge."""
    if decay is None or decay < 0.5:
        return growth * growth
    return growth


def describeTrials(result: "ModuleResult", last: int = 0) -> typing.List[str]:
    """One line per trial (only the last few if last > 0), for the console:
    what each P did. Makes it easy to see why a module gave no Ku."""
    lines = []
    for t in (result.trials[-last:] if last > 0 else result.trials):
        if t.decay is None:
            what = f"settled with {t.swingDeg:.1f} deg first overshoot, no ringing to measure"
        else:
            what = f"ringing: decay {t.decay:.2f} per half swing, period {1000 * t.periodS:.0f} ms"
        lines.append(f"    P = {t.p:6.1f}: {what}")
    return lines


class ZieglerNicholsTest(commands2.Command):
    """Finds Ku and Tu for every steering module. When it ends, results holds
    one ModuleResult per module (FL, FR, RL, RR) and onDone(results) is called."""

    def __init__(
        self,
        drivetrain,
        onDone: typing.Callable[[typing.List[ModuleResult]], None] = lambda r: None,
        startP: typing.Optional[float] = None,
        growth: float = 1.25,
        maxP: float = MAX_P,
        stepDeg: float = 10.0,
        settleS: float = 0.3,
        recordS: float = 0.6,
        currentLimitA: float = TEST_CURRENT_LIMIT_A,
    ) -> None:
        super().__init__()
        self.drive = drivetrain
        self.onDone = onDone
        self.startP = startP
        self.growth = growth
        self.maxP = maxP
        self.step = math.radians(stepDeg)
        self.settleS = settleS
        self.recordS = recordS
        self.currentLimitA = currentLimitA
        self.maxDutyInStep = 0.4  # at most 40 % power at the start of a step
        self.results: typing.List[ModuleResult] = []
        self.addRequirements(drivetrain)

    # ---- called every 5 ms from robot.py (real robot) ------------------------------

    def sample(self) -> None:
        if wpilib.RobotBase.isSimulation():
            return  # physics.py records the 5 ms readings in the simulator
        now = wpilib.Timer.getFPGATimestamp()
        for _, m in self.drive.modules:
            log = getattr(m, "fineLog", None)
            if log is not None:
                log.append((now, self._read(m)))

    @staticmethod
    def _read(m) -> float:
        enc = m.turningEncoder
        if enc.location == "rio":
            return enc.relative.getPosition()  # NEO sensor, radians, not wrapped
        return enc.getPosition()  # 0..2pi, unwrapped in _unwrap

    @staticmethod
    def _unwrap(values):
        out, prev, turns = [], None, 0.0
        for v in values:
            if prev is not None:
                d = v - prev
                if d > math.pi:
                    turns -= TAU
                elif d < -math.pi:
                    turns += TAU
            out.append(v + turns)
            prev = v
        return out

    # ---- the test --------------------------------------------------------------------

    def initialize(self) -> None:
        self.startGains = self.drive.gains
        p0 = self.startP if self.startP is not None else self.startGains.steerP
        self.safeP = p0
        self.p = {name: p0 for name, _ in self.drive.modules}
        self.results = [ModuleResult(name) for name, _ in self.drive.modules]
        self.direction = 1.0
        self.aborted = ""
        print(f"Steering current limit raised to {self.currentLimitA:.0f} A for this test.")
        for _, m in self.drive.modules:
            m.setSteeringTestMode(True, self.currentLimitA)
            m.setDrivingVoltage(0.0)
        self._startTrial()

    def _name(self, m) -> str:
        for name, mod in self.drive.modules:
            if mod is m:
                return name
        return ""

    def _stepFor(self, p: float) -> float:
        """Step size for a trial: small enough that P x step stays well under
        full power, so the motor isn't maxed out (Ziegler-Nichols assumes it
        isn't), but never under 2 degrees, which the sensor sees clearly."""
        return max(math.radians(2.0), min(self.step, self.maxDutyInStep / p))

    def _active(self):
        """(module, result) pairs still being tested."""
        return [
            (m, r) for (_, m), r in zip(self.drive.modules, self.results)
            if r.ku is None and not r.problem
        ]

    def _startTrial(self) -> None:
        now = wpilib.Timer.getFPGATimestamp()
        self.phase = "settle"
        self.phaseStart = now
        for (name, m), r in zip(self.drive.modules, self.results):
            testing = r.ku is None and not r.problem
            p = self.p[name] if testing else self.safeP
            m.applyGains(dataclasses.replace(self.startGains, steerP=p, steerI=0.0, steerD=0.0))
            m.turningVoltage = None
            m.fineLog = None
            m.znStart = self._read(m)  # hold where it is now
            m._steerTo(m.znStart % TAU)
        self.direction = -self.direction  # alternate step directions

    def execute(self) -> None:
        if self.aborted:
            return
        now = wpilib.Timer.getFPGATimestamp()
        if self.phase == "settle":
            if now - self.phaseStart >= self.settleS:
                self.phase = "record"
                self.phaseStart = now
                for m, _ in self._active():
                    m.znStart = self._read(m)
                    m.znTarget = m.znStart + self.direction * self._stepFor(self.p[self._name(m)])
                    m.fineLog = [(now, m.znStart)]
                    m._steerTo(m.znTarget % TAU)
            return

        # recording: watch for a runaway (a backwards motor or encoder)
        for m, r in self._active():
            if now - self.phaseStart > 0.15 and m.fineLog:
                err = abs(m.znTarget - self._unwrap([x for _, x in m.fineLog])[-1])
                if err > math.radians(60):
                    self.aborted = (
                        f"{r.name} steering ran away from its target: a steering motor or "
                        "encoder is backwards. Run examples/00_03_steeronebyone first."
                    )
                    return
        if now - self.phaseStart < self.recordS:
            return

        for m, r in self._active():
            log = m.fineLog or []
            m.fineLog = None
            times = [t for t, _ in log]
            readings = self._unwrap([x for _, x in log])
            trial = analyzeStep(times, readings, m.znTarget)
            trial.p = self.p[r.name]
            r.trials.append(trial)
            p = self.p[r.name]
            if trial.decay is not None and trial.decay >= SUSTAINED_DECAY:
                r.ku, r.tu = self._ultimate(r)
            elif p >= self.maxP * 0.999:
                r.problem = f"never kept oscillating, even at P = {p:.1f}"
            else:
                self.p[r.name] = min(self.maxP, p * growthFor(trial.decay, self.growth))
        if self._active():
            self._startTrial()

    @staticmethod
    def _ultimate(r: ModuleResult):
        """Ku where the swings stop shrinking (decay reaches SUSTAINED_DECAY),
        interpolated between the last two trials (log scale), and the period there."""
        last = r.trials[-1]
        prev = r.trials[-2] if len(r.trials) >= 2 else None
        ku, tu = last.p, last.periodS
        line = SUSTAINED_DECAY
        if prev is not None and prev.decay is not None and prev.decay < line <= last.decay:
            a, b = math.log(prev.decay), math.log(last.decay)
            f = (math.log(line) - a) / (b - a)
            ku = math.exp(math.log(prev.p) + f * (math.log(last.p) - math.log(prev.p)))
            if prev.periodS is not None and last.periodS is not None:
                tu = prev.periodS + f * (last.periodS - prev.periodS)
        return ku, tu

    def isFinished(self) -> bool:
        return bool(self.aborted) or not self._active()

    def end(self, interrupted: bool) -> None:
        for _, m in self.drive.modules:
            m.fineLog = None
        self.drive.applyGains(self.startGains)  # back to the gains it started with
        for _, m in self.drive.modules:
            m.setSteeringTestMode(False)  # normal current limit and signal rate again
        for (_, m), r in zip(self.drive.modules, self.results):
            m._steerTo(self._read(m) % TAU)
            if r.ku is None and not r.problem:
                r.problem = self.aborted or ("stopped before finishing" if interrupted else "")
        self.onDone(self.results)


class SteeringStepCheck(commands2.Command):
    """Steers every wheel back and forth by stepDeg a few times with the gains
    the drivetrain has now, and measures overshoot and settling time.

    When it ends, onDone(report) is called with a dict:
      overshootPct  worst overshoot of any module, percent of the step
      settleS       slowest time to stay within 2 degrees, seconds (None = never)
      perModule     {name: (overshootPct, settleS)}
    """

    def __init__(self, drivetrain, onDone=lambda report: None, stepDeg: float = 45.0, steps: int = 4, stepS: float = 1.0) -> None:
        super().__init__()
        self.drive = drivetrain
        self.onDone = onDone
        self.step = math.radians(stepDeg)
        self.steps = steps
        self.stepS = stepS
        self.addRequirements(drivetrain)

    def initialize(self) -> None:
        self.n = 0
        self.worst = {name: (0.0, 0.0) for name, _ in self.drive.modules}
        self.base = {name: ZieglerNicholsTest._read(m) for name, m in self.drive.modules}
        for _, m in self.drive.modules:
            m.setDrivingVoltage(0.0)
            m.turningVoltage = None
        self._next()

    def _next(self) -> None:
        self.t0 = wpilib.Timer.getFPGATimestamp()
        sign = 1.0 if self.n % 2 == 0 else -1.0
        self.logs = {}
        for name, m in self.drive.modules:
            start = ZieglerNicholsTest._read(m)
            target = self.base[name] + (self.step if sign > 0 else 0.0)
            self.logs[name] = (start, target, [])
            m._steerTo(target % TAU)

    def execute(self) -> None:
        now = wpilib.Timer.getFPGATimestamp()
        for name, m in self.drive.modules:
            self.logs[name][2].append((now - self.t0, ZieglerNicholsTest._read(m)))
        if now - self.t0 < self.stepS:
            return
        for name, (start, target, log) in self.logs.items():
            xs = ZieglerNicholsTest._unwrap([x for _, x in log])
            span = target - start
            if abs(span) < 1e-6:
                continue
            progress = [(x - start) / span for x in xs]
            over = max(0.0, (max(progress) - 1.0) * 100.0)
            tol = math.radians(2.0) / abs(span)
            settle = None
            for i in range(len(progress)):
                if all(abs(p - 1.0) <= tol for p in progress[i:]):
                    settle = log[i][0]
                    break
            wo, ws = self.worst[name]
            ws = None if (settle is None or ws is None) else max(ws, settle)
            self.worst[name] = (max(wo, over), ws)
        self.n += 1
        if self.n < self.steps:
            self._next()

    def isFinished(self) -> bool:
        return self.n >= self.steps

    def end(self, interrupted: bool) -> None:
        overs = [o for o, _ in self.worst.values()]
        settles = [s for _, s in self.worst.values()]
        report = {
            "overshootPct": max(overs) if overs else 0.0,
            "settleS": None if any(s is None for s in settles) else max(settles),
            "perModule": dict(self.worst),
            "interrupted": interrupted,
        }
        self.onDone(report)

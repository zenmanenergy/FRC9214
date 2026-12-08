#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#
# Python (RobotPy 2026) port of REV's EasySwerve-Java-Template v2026.0
# (subsystems/EasySwerveModule.java).
#

import math
import typing

from rev import ClosedLoopSlot, PersistMode, ResetMode, SparkMax
from wpimath.geometry import Rotation2d
from wpimath.kinematics import SwerveModulePosition, SwerveModuleState

from . import configs
from .constants import ModuleConstants
from ..tuning.gains import TunedGains
from .steeringencoder import RioSteeringEncoder, SparkSteeringEncoder


# The gains the SPARK MAXes themselves use (the rest run on the roboRIO)
SPARK_GAIN_FIELDS = ("driveP", "driveKS", "driveKV", "steerP", "steerI", "steerD", "steerIZoneDeg")


class EasySwerveModule:
    def __init__(
        self,
        drivingCANId: int,
        turningCANId: int,
        chassisAngularOffset: float,
        drivingMotorOnBottom: bool,
        turningMotorOnBottom: bool,
        gains: typing.Optional[TunedGains] = None,
        name: str = "",
        steeringEncoderDio: typing.Optional[int] = None,
        steeringEncoderOffset: float = 0.0,
        steeringEncoderReversed: bool = False,
    ) -> None:
        """Constructs an EasySwerveModule and configures the driving and turning
        motor, encoder, and PID controller. This configuration is specific to the
        REV EasySwerve Module built with NEOs (or NEO 2.0s), SPARK MAXs, and a
        Through Bore Encoder (V1 or V2).
        """
        self.drivingSpark = SparkMax(drivingCANId, SparkMax.MotorType.kBrushless)
        self.turningSpark = SparkMax(turningCANId, SparkMax.MotorType.kBrushless)

        self.name = name
        self.drivingEncoder = self.drivingSpark.getEncoder()
        # Steering angle, wherever the Through Bore Encoder is wired
        # (see subsystems/steeringencoder.py). Radians 0..2pi either way.
        if configs.steeringEncoderLocation() == "rio":
            if steeringEncoderDio is None:
                raise ValueError(
                    f"module {name}: steering encoders are set to the roboRIO but "
                    "no DIO channel was given (DriveConstants.k...SteeringEncoderDio)"
                )
            self.turningEncoder = RioSteeringEncoder(
                self.turningSpark, steeringEncoderDio, steeringEncoderOffset, name,
                reversed=steeringEncoderReversed,
            )
        else:
            self.turningEncoder = SparkSteeringEncoder(self.turningSpark)

        self.drivingClosedLoopController = self.drivingSpark.getClosedLoopController()
        self.turningClosedLoopController = self.turningSpark.getClosedLoopController()

        # Apply the respective configurations to the SPARKS. Reset parameters
        # before applying the configuration to bring the SPARK to a known good
        # state. Persist the settings to the SPARK to avoid losing them on a
        # power cycle.
        self.gains = gains if gains is not None else TunedGains()
        self.drivingInverted = drivingMotorOnBottom
        self.turningInverted = not turningMotorOnBottom
        self.encoderReversed = steeringEncoderReversed
        self.fastSteeringSignals = False
        self.steeringCurrentLimitA = configs.kSteeringCurrentLimitA

        # While autotune runs a motor open-loop these hold the commanded
        # volts; None means normal closed-loop control.
        self.drivingVoltage: typing.Optional[float] = None
        self.turningVoltage: typing.Optional[float] = None

        # Steering friction push last sent with the steering setpoint (volts),
        # and the setpoint itself (encoder frame, radians)
        self.turningFeedforward = 0.0
        self.turningTarget: typing.Optional[float] = None
        self.steerDeadbandRad = math.radians(ModuleConstants.kSteerFrictionDeadbandDeg)

        # SPARK MAXes that refused their settings: role -> error text. The
        # module will not move until this is empty (see configured).
        self.configProblems: typing.Dict[str, str] = {}
        self._configure("drive", self.drivingSpark,
                        configs.drivingConfig(self.drivingInverted, self.gains), True)
        self._configure("steer", self.turningSpark, self._turningConfig(self.gains), True)

        self.chassisAngularOffset = chassisAngularOffset
        self.desiredState = SwerveModuleState(
            0.0, Rotation2d(self.turningEncoder.getPosition())
        )
        self.drivingEncoder.setPosition(0)

    def getState(self) -> SwerveModuleState:
        """Returns the current state of the module."""
        # Apply chassis angular offset to the encoder position to get the
        # position relative to the chassis.
        return SwerveModuleState(
            self.drivingEncoder.getVelocity(),
            Rotation2d(self.turningEncoder.getPosition() - self.chassisAngularOffset),
        )

    def getPosition(self) -> SwerveModulePosition:
        """Returns the current position of the module."""
        # Apply chassis angular offset to the encoder position to get the
        # position relative to the chassis.
        return SwerveModulePosition(
            self.drivingEncoder.getPosition(),
            Rotation2d(self.turningEncoder.getPosition() - self.chassisAngularOffset),
        )

    def setDesiredState(self, desiredState: SwerveModuleState) -> None:
        """Sets the desired state for the module.

        :param desiredState: Desired state with speed and angle.
        """
        if self._heldStill():
            return
        # Apply chassis angular offset to the desired state.
        correctedDesiredState = SwerveModuleState(
            desiredState.speed,
            desiredState.angle + Rotation2d(self.chassisAngularOffset),
        )

        # Optimize the reference state to avoid spinning further than 90 degrees.
        current = self.turningEncoder.getPosition()
        correctedDesiredState.optimize(Rotation2d(current))

        # Cosine scaling (WPILib's recommendation; not in REV's template): while
        # a wheel is still turning toward its angle, slow it down by how far off
        # it is, so wheels don't push the robot sideways or twist it while they
        # steer. Pointing right = full speed; 60 degrees off = half speed.
        error = correctedDesiredState.angle.radians() - current
        correctedDesiredState.speed *= max(0.0, math.cos(error))

        # Command driving and turning SPARKS towards their respective setpoints.
        self.drivingVoltage = None
        self.turningVoltage = None
        self.drivingClosedLoopController.setSetpoint(
            correctedDesiredState.speed, SparkMax.ControlType.kVelocity
        )
        self._steerTo(correctedDesiredState.angle.radians())

        self.desiredState = desiredState

    def resetEncoders(self) -> None:
        """Zeroes all the SwerveModule encoders."""
        self.drivingEncoder.setPosition(0)

    # ---- used by autotune ----------------------------------------------------

    def setDrivingVoltage(self, volts: float) -> None:
        """Run the drive motor open-loop at a voltage (autotune only)."""
        if volts and self._heldStill():
            return
        self.drivingVoltage = volts
        self.drivingSpark.setVoltage(volts)

    def setTurningVoltage(self, volts: float) -> None:
        """Run the steering motor open-loop at a voltage (autotune only)."""
        if volts and self._heldStill():
            return
        self.turningVoltage = volts
        self.turningSpark.setVoltage(volts)

    def holdAngle(self, robotRelativeAngle: Rotation2d) -> None:
        """Steer to an angle relative to the robot WITHOUT the usual 180 degree
        flip optimization, so every wheel ends up facing the same way."""
        self.turningVoltage = None
        self._steerTo((robotRelativeAngle + Rotation2d(self.chassisAngularOffset)).radians())

    def _frictionPush(self, target: float) -> float:
        error = (target - self.turningEncoder.getPosition() + math.pi) % math.tau - math.pi
        if self.gains.steerKS > 0 and abs(error) > self.steerDeadbandRad:
            return math.copysign(self.gains.steerKS, error)
        return 0.0

    def _steerTo(self, encoderAngle: float) -> None:
        """Send a steering setpoint (encoder frame, radians), adding a friction
        push in the direction of the error when it is outside the deadband."""
        if self._heldStill():
            return
        target = encoderAngle % math.tau
        ff = self._frictionPush(target)
        self.turningTarget = target
        self.turningFeedforward = ff
        self.turningClosedLoopController.setSetpoint(
            target, SparkMax.ControlType.kPosition, ClosedLoopSlot.kSlot0, ff
        )

    def updateSteeringFeedforward(self) -> None:
        """Re-aim the friction push at the current error. DriveSubsystem calls
        this every loop, so the push stays correct even if nothing resends the
        steering target (it is only resent when the push actually changes)."""
        if self.turningTarget is None or self.turningVoltage is not None or not self.configured:
            return
        ff = self._frictionPush(self.turningTarget)
        if ff != self.turningFeedforward:
            self.turningFeedforward = ff
            self.turningClosedLoopController.setSetpoint(
                self.turningTarget, SparkMax.ControlType.kPosition, ClosedLoopSlot.kSlot0, ff
            )

    def applyGains(self, gains: TunedGains) -> None:
        """Send new gains to both SPARKs right away. The full config is resent,
        exactly as at startup. Not written to SPARK flash: the saved tuning file
        is reapplied at every startup instead. If none of the gains the SPARKs
        use changed (the position autotune only changes roboRIO gains), the
        SPARKs are left alone: reconfiguring takes CAN time and resets them."""
        old, self.gains = self.gains, gains
        if all(getattr(old, f) == getattr(gains, f) for f in SPARK_GAIN_FIELDS):
            return
        self._configure("drive", self.drivingSpark, configs.drivingConfig(self.drivingInverted, gains))
        self._configure("steer", self.turningSpark, self._turningConfig(gains))

    def _configure(self, role: str, spark: SparkMax, config, persist: bool = False) -> None:
        """Send a full config to one SPARK MAX. If the SPARK refuses it (the
        usual reason: its firmware doesn't match the 2026 REVLib in this code;
        27.0.0 firmware, for one, removed the conversion-factor settings), don't crash: remember the problem,
        print what to do, and keep this module still (see configured). The
        check-up (examples/00_01_checkup) lists it with the firmware version."""
        try:
            spark.configure(
                config,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters if persist else PersistMode.kNoPersistParameters,
            )
            self.configProblems.pop(role, None)
        except RuntimeError as e:
            try:
                firmware = spark.getFirmwareString()
            except Exception:
                firmware = "unknown"
            self.configProblems[role] = str(e)
            print(
                f"[drive] {self.name} {role} SPARK MAX (CAN {spark.getDeviceId()}) refused its settings: {e}. "
                f"Its firmware is {firmware}; this code needs 2026 firmware (26.x, not 27 or later). "
                "Put 2026 firmware on every SPARK MAX with REV Hardware Client. This module will not "
                "move until then."
            )

    def _heldStill(self) -> bool:
        """If a SPARK MAX refused its settings, its motor would run with the
        wrong direction and no current limit: keep both motors off instead."""
        if self.configured:
            return False
        self.drivingSpark.setVoltage(0.0)
        self.turningSpark.setVoltage(0.0)
        return True

    @property
    def configured(self) -> bool:
        """True when both SPARK MAXes accepted their settings."""
        return not self.configProblems

    def _turningConfig(self, gains: TunedGains):
        return configs.turningConfig(
            self.turningInverted, gains, self.encoderReversed, self.fastSteeringSignals,
            self.steeringCurrentLimitA,
        )

    def setFastSteeringSignals(self, fast: bool) -> None:
        """Send the steering angle to the roboRIO every 5 ms instead of 20 ms
        (Ziegler-Nichols tuning only: it adds CAN traffic)."""
        self.fastSteeringSignals = fast
        self._configure("steer", self.turningSpark, self._turningConfig(self.gains))

    def setSteeringTestMode(self, on: bool, currentLimitA: float = 40) -> None:
        """Ziegler-Nichols tuning only. On: send the steering angle every 5 ms
        AND let the steering motor draw up to currentLimitA amps (normally 20).
        At 20 A the SPARK cuts the power so hard during a big P step that the
        wheel never swings freely and the test finds no Ku. Off: both back to
        normal. One config is sent to the SPARK."""
        self.fastSteeringSignals = on
        self.steeringCurrentLimitA = currentLimitA if on else configs.kSteeringCurrentLimitA
        self._configure("steer", self.turningSpark, self._turningConfig(self.gains))

    # ---- simple helpers for the setup examples (00_...) ---------------------------
    # Angles in degrees, + = counterclockwise seen from above.

    def steeringDeg(self) -> float:
        """Steering angle the SPARK steers by, degrees (0 = hex-key zero)."""
        return math.degrees(self.turningEncoder.getPosition())

    def absoluteDeg(self) -> typing.Optional[float]:
        """The Through Bore Encoder's angle, degrees with the zero applied, or
        None if it isn't sending a signal. (Encoders on the SPARK: same as
        steeringDeg.)"""
        if self.turningEncoder.location != "rio":
            return self.steeringDeg()
        a = self.turningEncoder.absoluteAngle()
        return None if a is None else math.degrees(a)

    def wheelMeters(self) -> float:
        """How far the wheel has rolled, meters (+ = forward)."""
        return self.drivingEncoder.getPosition()

    def wheelSpeed(self) -> float:
        """Wheel speed, meters per second."""
        return self.drivingEncoder.getVelocity()

    def spinSteering(self, volts: float) -> None:
        """Turn the steering motor at a fixed voltage, no PID
        (+ should turn the wheel counterclockwise seen from above)."""
        self.setTurningVoltage(volts)

    def spinWheel(self, volts: float) -> None:
        """Spin the drive wheel at a fixed voltage, no PID (+ should roll forward)."""
        self.setDrivingVoltage(volts)

    def stopMotors(self) -> None:
        """Both motors off (0 volts)."""
        self.setTurningVoltage(0.0)
        self.setDrivingVoltage(0.0)

    def pointAt(self, degrees: float) -> None:
        """Steer to an angle relative to the robot (0 = straight ahead,
        90 = pointing left), with the PID, and keep the wheel still."""
        self.setDrivingVoltage(0.0)
        self.holdAngle(Rotation2d.fromDegrees(degrees))

    def angleRelativeToRobotDeg(self) -> float:
        """Which way the wheel points relative to the robot, degrees
        (0 = straight ahead, 90 = left), -180 to 180."""
        return self.getState().angle.degrees()

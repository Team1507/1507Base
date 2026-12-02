//  ██╗    ██╗ █████╗ ██████╗ ██╗      ██████╗  ██████╗██╗  ██╗███████╗
//  ██║    ██║██╔══██╗██╔══██╗██║     ██╔═══██╗██╔════╝██║ ██╔╝██╔════╝
//  ██║ █╗ ██║███████║██████╔╝██║     ██║   ██║██║     █████╔╝ ███████╗
//  ██║███╗██║██╔══██║██╔══██╗██║     ██║   ██║██║     ██╔═██╗ ╚════██║
//  ╚███╔███╔╝██║  ██║██║  ██║███████╗╚██████╔╝╚██████╗██║  ██╗███████║
//   ╚══╝╚══╝ ╚═╝  ╚═╝╚═╝  ╚═╝╚══════╝ ╚═════╝  ╚═════╝╚═╝  ╚═╝╚══════╝
//                           TEAM 1507 WARLOCKS

package org.team1507.robot.subsystems;

import static edu.wpi.first.units.Units.*;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.DriveMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerMotorArrangement;

import org.team1507.lib.core.impl.ctre.CtreMotorConfigurator;
import org.team1507.lib.core.impl.ctre.Motor1507;
import org.team1507.lib.core.swerve.SwerveAccelLimiter;
import org.team1507.lib.core.swerve.SwerveModule1507;
import org.team1507.lib.core.swerve.SwerveModule1507.MathConfig;
import org.team1507.lib.core.util.MotorConfig;
import org.team1507.lib.core.util.MotorConfig.ControlMode;
import org.team1507.robot.Constants;
import org.team1507.robot.Constants.kSwerve;

// ─────────────────────────────────────────────────────────────────────────────
// SwerveConfig
//
// Everything about THIS robot's drivetrain hardware, in one place:
//
//   1. Tuner X paste zone — CAN IDs, encoder offsets, gear ratios, wheel size,
//      gains, module positions. Paste Tuner X's generated values here.
//   2. 1507 additions — settings Tuner X doesn't generate (FOC, supply limits).
//   3. Motor configs and module creation — built from 1 and 2.
//   4. Build-time checks — configProblems() is called at robot startup and
//      prints any problem to the Driver Station.
//
// How the drivetrain DRIVES (odometry, driving, commands) lives in Swerve.java.
// Season setup: paste the values from Tuner X into the TUNER X PASTE ZONE below.
// ─────────────────────────────────────────────────────────────────────────────
public final class SwerveConfig {

    private SwerveConfig() {}

    // ╔══════════════════════════════════════════════════════════════════╗
    // ║                 TUNER X PASTE ZONE — TunerConstants              ║
    // ║                                                                  ║
    // ║  The fields below use the SAME names, types, and units as the    ║
    // ║  TunerConstants.java file that Phoenix Tuner X's swerve project  ║
    // ║  generator creates. To update from Tuner X:                      ║
    // ║                                                                  ║
    // ║   1. Generate the project in Tuner X and open TunerConstants.java║
    // ║   2. Copy from "private static final Slot0Configs steerGains"    ║
    // ║      down to the last module's kBackRightYPos line.              ║
    // ║   3. Paste it over the matching lines below.                     ║
    // ║   4. Do NOT paste these generator lines; we don't use them:      ║
    // ║        kCANBus            (bus is Constants.SWERVE_BUS)          ║
    // ║        DrivetrainConstants, ConstantCreator, the FrontLeft/...   ║
    // ║        SwerveModuleConstants objects, createDrivetrain(), and    ║
    // ║        the TunerSwerveDrivetrain class                           ║
    // ║   5. Keep TUNED gains: if SysId has replaced the generator's     ║
    // ║      default steerGains/driveGains, don't paste over them.       ║
    // ║                                                                  ║
    // ║  Units match CTRE exactly:                                       ║
    // ║    driveGains: volts per DRIVE MOTOR rotation/sec                ║
    // ║    steerGains: volts per MODULE rotation (CANcoder)              ║
    // ║    kEncoderOffset: CANcoder MagnetOffset, written to the device  ║
    // ╚══════════════════════════════════════════════════════════════════╝

    @SuppressWarnings("unused")
    private static final class TunerConstants {

        // Both sets of gains need to be tuned to your individual robot.

        // The steer motor uses any SwerveModule.SteerRequestType control request with the
        // output type specified by SwerveModuleConstants.SteerMotorClosedLoopOutput
        private static final Slot0Configs steerGains = new Slot0Configs()
            .withKP(70).withKI(0).withKD(0.2)
            .withKS(0.08).withKV(2.2).withKA(0)
            .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);
        // When using closed-loop control, the drive motor uses the control
        // output type specified by SwerveModuleConstants.DriveMotorClosedLoopOutput
        private static final Slot0Configs driveGains = new Slot0Configs()
            .withKP(2.0).withKI(0).withKD(0)
            .withKS(0.12).withKV(2.75).withKA(0.32);

        // The closed-loop output type to use for the steer motors;
        // This affects the PID/FF gains for the steer motors
        private static final ClosedLoopOutputType kSteerClosedLoopOutput = ClosedLoopOutputType.Voltage;
        // The closed-loop output type to use for the drive motors;
        // This affects the PID/FF gains for the drive motors
        private static final ClosedLoopOutputType kDriveClosedLoopOutput = ClosedLoopOutputType.Voltage;

        // The type of motor used for the drive motor
        private static final DriveMotorArrangement kDriveMotorType = DriveMotorArrangement.TalonFX_Integrated;
        // The type of motor used for the steer motor
        private static final SteerMotorArrangement kSteerMotorType = SteerMotorArrangement.TalonFX_Integrated;

        // The remote sensor feedback type to use for the steer motors;
        // When not Pro-licensed, Fused*/Sync* automatically fall back to Remote*
        private static final SteerFeedbackType kSteerFeedbackType = SteerFeedbackType.FusedCANcoder;

        // The stator current at which the wheels start to slip;
        // This needs to be tuned to your individual robot
        private static final Current kSlipCurrent = Amps.of(80.0);

        // Initial configs for the drive and steer motors and the azimuth encoder; these cannot be null.
        // Some configs will be overwritten; check the `with*InitialConfigs()` API documentation.
        private static final TalonFXConfiguration driveInitialConfigs = new TalonFXConfiguration();
        private static final TalonFXConfiguration steerInitialConfigs = new TalonFXConfiguration()
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withStatorCurrentLimit(Amps.of(60))
                    .withStatorCurrentLimitEnable(true)
            );
        private static final CANcoderConfiguration encoderInitialConfigs = new CANcoderConfiguration();

        // Theoretical free speed (m/s) at 12 V applied output;
        // This needs to be tuned to your individual robot
        public static final LinearVelocity kSpeedAt12Volts = MetersPerSecond.of(5.04);

        // Every 1 rotation of the azimuth results in kCoupleRatio drive motor turns;
        // This may need to be tuned to your individual robot
        private static final double kCoupleRatio = 3.5714285714285716;

        private static final double kDriveGearRatio = 6.122448979591837;
        // MK5n steering ratio: 287:11 (from SDS)
        private static final double kSteerGearRatio = 287.0 / 11.0;
        private static final Distance kWheelRadius = Inches.of(2.0);

        private static final boolean kInvertLeftSide = false;
        private static final boolean kInvertRightSide = true;

        private static final int kPigeonId = 30;

        // Front Left
        private static final int kFrontLeftDriveMotorId = 7;
        private static final int kFrontLeftSteerMotorId = 8;
        private static final int kFrontLeftEncoderId = 9;
        private static final Angle kFrontLeftEncoderOffset = Rotations.of(0.129150390625);
        private static final boolean kFrontLeftSteerMotorInverted = false;
        private static final boolean kFrontLeftEncoderInverted = false;

        private static final Distance kFrontLeftXPos = Inches.of(10.7375);
        private static final Distance kFrontLeftYPos = Inches.of(10.7375);

        // Front Right
        private static final int kFrontRightDriveMotorId = 1;
        private static final int kFrontRightSteerMotorId = 2;
        private static final int kFrontRightEncoderId = 3;
        private static final Angle kFrontRightEncoderOffset = Rotations.of(-0.28515625);
        private static final boolean kFrontRightSteerMotorInverted = false;
        private static final boolean kFrontRightEncoderInverted = false;

        private static final Distance kFrontRightXPos = Inches.of(10.7375);
        private static final Distance kFrontRightYPos = Inches.of(-10.7375);

        // Back Left
        private static final int kBackLeftDriveMotorId = 4;
        private static final int kBackLeftSteerMotorId = 5;
        private static final int kBackLeftEncoderId = 6;
        private static final Angle kBackLeftEncoderOffset = Rotations.of(-0.436767578125);
        private static final boolean kBackLeftSteerMotorInverted = false;
        private static final boolean kBackLeftEncoderInverted = false;

        private static final Distance kBackLeftXPos = Inches.of(-10.7375);
        private static final Distance kBackLeftYPos = Inches.of(10.7375);

        // Back Right
        private static final int kBackRightDriveMotorId = 10;
        private static final int kBackRightSteerMotorId = 11;
        private static final int kBackRightEncoderId = 12;
        private static final Angle kBackRightEncoderOffset = Rotations.of(0.138671875);
        private static final boolean kBackRightSteerMotorInverted = false;
        private static final boolean kBackRightEncoderInverted = false;

        private static final Distance kBackRightXPos = Inches.of(-10.7375);
        private static final Distance kBackRightYPos = Inches.of(-10.7375);
    }

    // ╔══════════════════════════════════════════════════════════════════╗
    // ║                        1507 ADDITIONS                            ║
    // ║                                                                  ║
    // ║  Settings Tuner X's generator does not produce. Pasting a new    ║
    // ║  TunerConstants block never changes these.                       ║
    // ╚══════════════════════════════════════════════════════════════════╝

    /**
     * Use FOC commutation on all swerve motors. Requires Phoenix Pro on every
     * drive and steer motor (we are licensed). FOC gives about 15% more power
     * and more torque per amp.
     */
    // TODO(SEASON SWERVE-1): set false if the swerve motors are not Pro-licensed.
    private static final boolean USE_FOC = true;

    /**
     * Supply (battery-side) current limits. These cap how hard each motor can
     * pull on the battery and are the main brownout protection.
     * Starting values match Team 340's MK5n robot (4 drive x 28 A = 112 A total).
     * Raise them only with match logs showing voltage stays healthy.
     */
    private static final Current DRIVE_SUPPLY_LIMIT = Amps.of(28.0);
    private static final Current STEER_SUPPLY_LIMIT = Amps.of(40.0);

    /**
     * Acceleration limits applied to every drive() call (see SwerveAccelLimiter).
     * Hard acceleration is when the drive motors pull the most current, so these
     * also protect the battery. Starting values are Team 340's 2026 MK5n robot.
     */
    private static final double SLIP_ACCEL_MPS2 = 15.0;
    private static final double TORQUE_ACCEL_MPS2 = 10.0;
    private static final double ANGULAR_ACCEL_DEG_PER_S2 = 1830.0;

    /** Kraken X60 free speed with FOC (rotations/sec): 5800 RPM. */
    private static final double KRAKEN_X60_FOC_FREE_RPS = 5800.0 / 60.0;

    // ─────────────────────────────────────────────────────────────────
    // Values other code reads (computed from the paste zone)
    // ─────────────────────────────────────────────────────────────────

    /** Maximum translational speed (m/s): Tuner X's kSpeedAt12Volts. */
    public static final double MAX_SPEED = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);

    /** Distance from robot center to a module (m). */
    public static final double DRIVE_BASE_RADIUS = Math.hypot(
        TunerConstants.kFrontLeftXPos.in(Meters), TunerConstants.kFrontLeftYPos.in(Meters));

    /** Maximum chassis angular rate (rad/s) = v_max / drive-base radius. */
    public static final double MAX_ANGULAR_RATE = MAX_SPEED / DRIVE_BASE_RADIUS;

    /** The acceleration limits above, in the units SwerveAccelLimiter uses (turning in rad/s²). */
    public static final SwerveAccelLimiter.Limits ACCEL_LIMITS = new SwerveAccelLimiter.Limits(
        SLIP_ACCEL_MPS2, TORQUE_ACCEL_MPS2, Math.toRadians(ANGULAR_ACCEL_DEG_PER_S2), MAX_SPEED);

    // ============================================================
    // Motor configs — built ONCE from the paste zone, then copied per module
    // ============================================================

    private static final MotorConfig DRIVE_CONFIG = buildDriveConfig();
    private static final MotorConfig STEER_CONFIG = buildSteerConfig();

    private static MotorConfig buildDriveConfig() {
        Slot0Configs g = TunerConstants.driveGains;
        MotorConfig.Builder b = MotorConfig.builder(ControlMode.VELOCITY)
            .withPID(g.kP, g.kI, g.kD)
            .withFeedforward(g.kS, g.kV, g.kA)
            .withStatorCurrentLimit(TunerConstants.kSlipCurrent)
            .withSupplyCurrentLimit(DRIVE_SUPPLY_LIMIT)
            .withBrake();
        if (USE_FOC) b.withFOC();
        return b.build();
    }

    private static MotorConfig buildSteerConfig() {
        Slot0Configs g = TunerConstants.steerGains;
        FeedbackSensorSourceValue source = switch (TunerConstants.kSteerFeedbackType) {
            case FusedCANcoder  -> FeedbackSensorSourceValue.FusedCANcoder;
            case SyncCANcoder   -> FeedbackSensorSourceValue.SyncCANcoder;
            case RemoteCANcoder -> FeedbackSensorSourceValue.RemoteCANcoder;
            default -> throw new IllegalStateException(
                "Swerve: unsupported kSteerFeedbackType " + TunerConstants.kSteerFeedbackType);
        };
        double statorLimit = TunerConstants.steerInitialConfigs.CurrentLimits.StatorCurrentLimit;
        MotorConfig.Builder b = MotorConfig.builder(ControlMode.POSITION)
            .withPID(g.kP, g.kI, g.kD)
            .withFeedforward(g.kS, g.kV, g.kA)
            .withStaticFeedforwardSign(g.StaticFeedforwardSign)
            .withStatorCurrentLimit(Amps.of(statorLimit))
            .withSupplyCurrentLimit(STEER_SUPPLY_LIMIT)
            .withFeedbackSensor(source)
            .withRotorToSensorRatio(TunerConstants.kSteerGearRatio)
            .withSensorToMechanismRatio(1.0)
            .withContinuousWrap()
            .withStallCurrentThreshold(0.75 * statorLimit);
        if (USE_FOC) b.withFOC();
        return b.build();
    }

    /** Wheel/steer math shared by all four modules. */
    private static final MathConfig MODULE_MATH = new MathConfig(
        TunerConstants.kDriveGearRatio,
        TunerConstants.kCoupleRatio,
        TunerConstants.kWheelRadius.in(Meters)
    );

    // ============================================================
    // What Swerve.java uses
    // ============================================================

    /** The front-left module, built from the paste zone. */
    static SwerveModule1507 frontLeft() {
        return createModule("FrontLeft",
            TunerConstants.kFrontLeftDriveMotorId, TunerConstants.kFrontLeftSteerMotorId,
            TunerConstants.kFrontLeftEncoderId, TunerConstants.kFrontLeftEncoderOffset,
            TunerConstants.kInvertLeftSide, TunerConstants.kFrontLeftSteerMotorInverted,
            TunerConstants.kFrontLeftEncoderInverted);
    }

    /** The front-right module, built from the paste zone. */
    static SwerveModule1507 frontRight() {
        return createModule("FrontRight",
            TunerConstants.kFrontRightDriveMotorId, TunerConstants.kFrontRightSteerMotorId,
            TunerConstants.kFrontRightEncoderId, TunerConstants.kFrontRightEncoderOffset,
            TunerConstants.kInvertRightSide, TunerConstants.kFrontRightSteerMotorInverted,
            TunerConstants.kFrontRightEncoderInverted);
    }

    /** The back-left module, built from the paste zone. */
    static SwerveModule1507 backLeft() {
        return createModule("BackLeft",
            TunerConstants.kBackLeftDriveMotorId, TunerConstants.kBackLeftSteerMotorId,
            TunerConstants.kBackLeftEncoderId, TunerConstants.kBackLeftEncoderOffset,
            TunerConstants.kInvertLeftSide, TunerConstants.kBackLeftSteerMotorInverted,
            TunerConstants.kBackLeftEncoderInverted);
    }

    /** The back-right module, built from the paste zone. */
    static SwerveModule1507 backRight() {
        return createModule("BackRight",
            TunerConstants.kBackRightDriveMotorId, TunerConstants.kBackRightSteerMotorId,
            TunerConstants.kBackRightEncoderId, TunerConstants.kBackRightEncoderOffset,
            TunerConstants.kInvertRightSide, TunerConstants.kBackRightSteerMotorInverted,
            TunerConstants.kBackRightEncoderInverted);
    }

    /** Module positions in FL, FR, BL, BR order (the order Swerve passes modules in). */
    static SwerveDriveKinematics kinematics() {
        return new SwerveDriveKinematics(
            new Translation2d(TunerConstants.kFrontLeftXPos,  TunerConstants.kFrontLeftYPos),
            new Translation2d(TunerConstants.kFrontRightXPos, TunerConstants.kFrontRightYPos),
            new Translation2d(TunerConstants.kBackLeftXPos,   TunerConstants.kBackLeftYPos),
            new Translation2d(TunerConstants.kBackRightXPos,  TunerConstants.kBackRightYPos)
        );
    }

    /** CAN ID of the Pigeon 2 gyro. */
    static int pigeonId() {
        return TunerConstants.kPigeonId;
    }

    // ============================================================
    // Safety checks (called at robot startup, printed to Driver Station)
    // ============================================================

    /**
     * Throws if the pasted TunerConstants picked a setting our swerve code
     * does not support, instead of silently driving with the wrong units.
     */
    static void checkPastedSettings() {
        if (TunerConstants.kDriveClosedLoopOutput != ClosedLoopOutputType.Voltage
                || TunerConstants.kSteerClosedLoopOutput != ClosedLoopOutputType.Voltage) {
            throw new IllegalStateException(
                "Swerve: 1507 swerve supports Voltage closed-loop output only. "
                + "Regenerate in Tuner X with Voltage, or add TorqueCurrentFOC support.");
        }
        if (TunerConstants.kDriveMotorType != DriveMotorArrangement.TalonFX_Integrated
                || TunerConstants.kSteerMotorType != SteerMotorArrangement.TalonFX_Integrated) {
            throw new IllegalStateException(
                "Swerve: 1507 swerve supports TalonFX-integrated motors (Kraken X60/X44) only.");
        }
    }

    /**
     * Returns one plain-English message per configuration problem, or empty.
     * Called at robot startup; each problem is printed to the Driver Station.
     */
    static List<String> configProblems() {
        List<String> problems = new ArrayList<>();

        // --- Units: drive kV must be volts per MOTOR rps (~0.12). Check for m/s mistake.
        double kV = TunerConstants.driveGains.kV;
        if (kV < 0.05 || kV > 0.25) {
            problems.add("driveGains.kV = " + kV + " is outside 0.05-0.25 V per motor rps. "
                + "Expected about 12 V / motor free speed (~0.12). Is it in m/s units?");
        }
        if (TunerConstants.driveGains.kP > 1.0) {
            problems.add("driveGains.kP = " + TunerConstants.driveGains.kP
                + " is very high for volts per motor rps of error (340 uses 0.25).");
        }
        if (TunerConstants.steerGains.kP <= 0.0) {
            problems.add("steerGains.kP must be positive or the wheels will not steer.");
        }

        // --- Mechanics
        checkGearRatio(problems, "kDriveGearRatio", TunerConstants.kDriveGearRatio);
        checkGearRatio(problems, "kSteerGearRatio", TunerConstants.kSteerGearRatio);
        double wheelIn = TunerConstants.kWheelRadius.in(Inches);
        if (wheelIn < 1.5 || wheelIn > 2.5) {
            problems.add("kWheelRadius = " + wheelIn + " in. Radius, not diameter? (a 4 in wheel has a 2 in radius)");
        }
        double expectedSpeed = KRAKEN_X60_FOC_FREE_RPS / TunerConstants.kDriveGearRatio
            * 2.0 * Math.PI * TunerConstants.kWheelRadius.in(Meters);
        if (Math.abs(MAX_SPEED - expectedSpeed) > 0.10 * expectedSpeed) {
            problems.add(String.format(
                "kSpeedAt12Volts = %.2f m/s, but gear ratio and wheel size give %.2f m/s. "
                + "Did the ratio or wheel change without updating it?", MAX_SPEED, expectedSpeed));
        }

        // --- CAN IDs: no duplicates across the drivetrain (all share one CAN bus).
        int[] ids = {
            TunerConstants.kFrontLeftDriveMotorId,  TunerConstants.kFrontLeftSteerMotorId,  TunerConstants.kFrontLeftEncoderId,
            TunerConstants.kFrontRightDriveMotorId, TunerConstants.kFrontRightSteerMotorId, TunerConstants.kFrontRightEncoderId,
            TunerConstants.kBackLeftDriveMotorId,   TunerConstants.kBackLeftSteerMotorId,   TunerConstants.kBackLeftEncoderId,
            TunerConstants.kBackRightDriveMotorId,  TunerConstants.kBackRightSteerMotorId,  TunerConstants.kBackRightEncoderId,
            TunerConstants.kPigeonId
        };
        Set<Integer> seen = new HashSet<>();
        for (int id : ids) {
            if (!seen.add(id)) {
                problems.add("CAN ID " + id + " is used by more than one drivetrain device.");
            }
        }

        // --- Encoder offsets must be within one rotation (they are CANcoder MagnetOffset values).
        Angle[] offsets = {
            TunerConstants.kFrontLeftEncoderOffset, TunerConstants.kFrontRightEncoderOffset,
            TunerConstants.kBackLeftEncoderOffset,  TunerConstants.kBackRightEncoderOffset
        };
        for (Angle offset : offsets) {
            double rot = offset.in(Rotations);
            if (rot < -1.0 || rot > 1.0) {
                problems.add("Encoder offset " + rot + " rotations is outside -1..1. Degrees instead of rotations?");
            }
        }

        // --- Module positions: kinematics assumes FL, FR, BL, BR order (+X forward, +Y left).
        checkQuadrant(problems, "FrontLeft",  TunerConstants.kFrontLeftXPos,  TunerConstants.kFrontLeftYPos,   1,  1);
        checkQuadrant(problems, "FrontRight", TunerConstants.kFrontRightXPos, TunerConstants.kFrontRightYPos,  1, -1);
        checkQuadrant(problems, "BackLeft",   TunerConstants.kBackLeftXPos,   TunerConstants.kBackLeftYPos,   -1,  1);
        checkQuadrant(problems, "BackRight",  TunerConstants.kBackRightXPos,  TunerConstants.kBackRightYPos,  -1, -1);

        // --- Current limits: supply limits are our brownout protection.
        if (DRIVE_SUPPLY_LIMIT.in(Amps) <= 0.0 || STEER_SUPPLY_LIMIT.in(Amps) <= 0.0) {
            problems.add("Supply current limits must be positive.");
        }
        if (DRIVE_SUPPLY_LIMIT.in(Amps) > TunerConstants.kSlipCurrent.in(Amps)) {
            problems.add("DRIVE_SUPPLY_LIMIT is above kSlipCurrent (the drive stator limit).");
        }

        // --- Acceleration limits: zero or negative would stop the robot from moving.
        checkPositive(problems, "SLIP_ACCEL_MPS2", SLIP_ACCEL_MPS2);
        checkPositive(problems, "TORQUE_ACCEL_MPS2", TORQUE_ACCEL_MPS2);
        checkPositive(problems, "ANGULAR_ACCEL_DEG_PER_S2", ANGULAR_ACCEL_DEG_PER_S2);

        return problems;
    }

    private static void checkPositive(List<String> problems, String name, double value) {
        if (value <= 0.0) {
            problems.add(name + " must be positive (it is " + value + "); the robot could not move.");
        }
    }

    private static void checkGearRatio(List<String> problems, String name, double ratio) {
        if (ratio <= 1.0) {
            problems.add(name + " = " + ratio + ". Gear ratios are motor turns per wheel/module "
                + "turn (> 1). Typed upside down?");
        }
    }

    private static void checkQuadrant(
        List<String> problems, String name, Distance x, Distance y, int xSign, int ySign
    ) {
        if (Math.signum(x.in(Meters)) != xSign || Math.signum(y.in(Meters)) != ySign) {
            problems.add(name + " position (" + x.in(Inches) + " in, " + y.in(Inches)
                + " in) is in the wrong corner. +X is forward, +Y is left.");
        }
    }

    // ============================================================
    // Module factory
    // ============================================================

    /**
     * Builds one swerve module. The encoder offset is written directly to the
     * CANcoder device (MagnetOffset) so the absolute position already reads 0
     * when the wheel points forward — no runtime offset math in the module.
     */
    private static SwerveModule1507 createModule(
        String name,
        int driveId, int steerId, int encoderId,
        Angle encoderOffset,
        boolean driveInverted, boolean steerInverted, boolean encoderInverted
    ) {
        CANcoder encoder = new CANcoder(encoderId, Constants.SWERVE_BUS);
        CANcoderConfiguration encoderConfig = TunerConstants.encoderInitialConfigs;
        encoderConfig.MagnetSensor.MagnetOffset = encoderOffset.in(Rotations);
        encoderConfig.MagnetSensor.SensorDirection = encoderInverted
            ? SensorDirectionValue.Clockwise_Positive
            : SensorDirectionValue.CounterClockwise_Positive;
        CtreMotorConfigurator.applyWithRetry("CANcoder " + encoderId,
            () -> encoder.getConfigurator().apply(encoderConfig));

        MotorConfig driveConfig = MotorConfig.copy(DRIVE_CONFIG)
            .inverted(driveInverted)
            .build();
        MotorConfig steerConfig = MotorConfig.copy(STEER_CONFIG)
            .withRemoteSensorId(encoderId)
            .inverted(steerInverted)
            .build();

        Motor1507 drive = new Motor1507("Swerve/" + name + "/Drive", Motor1507.Type.FX,
            driveId, Constants.SWERVE_BUS, driveConfig);
        Motor1507 steer = new Motor1507("Swerve/" + name + "/Steer", Motor1507.Type.FX,
            steerId, Constants.SWERVE_BUS, steerConfig);

        return new SwerveModule1507(name, drive, steer, encoder, MODULE_MATH,
            kSwerve.DRIVE_METERS_SCALE);
    }
}

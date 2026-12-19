package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import java.util.List;

@Autonomous(name = "Auto_Bucket_Shoot_Move_IMU", group = "Autonomous")
public class Auto_Bucket_Shoot_Move_IMU extends LinearOpMode {

    // Servo Positions (Match TeleOp_Mecanum: 0.625 = fully stowed, 0.535 = deployed)
    private static final double RAMP_RAISED_POS   = 0.625; // Stowed UP (keeps ramp off the ground on Init & Auto)
    private static final double RAMP_DEPLOYED_POS = 0.535; // Deployed DOWN (unused while auto ramp deploy is disabled)
    private static final double GATE_CLOSED_POS   = 0.25;
    private static final double GATE_OPEN_POS     = 0.65;

    // goBILDA 5000-0002-4008 Encoder Constants (Match TeleOp_Mecanum)
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double SHOOTER_TARGET_TPS    = 950.0; // ~2036 RPM
    private static final double SHOOTER_TOLERANCE_TPS = 80.0;  // Must be within +/- 80 TPS
    private static final long   SPINUP_SETTLE_MS      = 2000;  // Hold at speed for 2 seconds to stabilize before shooting
    private static final long   SPINUP_TIMEOUT_MS     = 6000;  // Safety fallback so auto never stalls

    // Intake & Feed Timing
    private static final double INTAKE_POWER     = 1.0;  // 100% power to 3:1 geared intake
    private static final long   FEED_DURATION_MS = 2500; // Time to feed & launch all preloads

    // Odometry P-Controller Gains & Target Park Coordinates (in millimeters)
    private static final double KP_TRANSLATE   = 0.0028;
    private static final double KP_HEADING     = 0.030;
    private static final double POS_TOLERANCE  = 18.0; // +/- 18mm (~0.7 inch) accuracy
    private static final double ANG_TOLERANCE  = 2.0;  // +/- 2 degrees heading accuracy
    private static final double TARGET_PARK_X  = 300.0; // Drive 300mm (~11.8 in) forward after shooting
    private static final double TARGET_PARK_Y  = 0.0;   // 0mm sideways strafe

    // Hardware Declarations
    private DcMotorEx leftFrontDrive     = null;
    private DcMotorEx rightFrontDrive    = null;
    private DcMotorEx leftBackDrive      = null;
    private DcMotorEx rightBackDrive     = null;
    private DcMotorEx intakeMotorLeft    = null;
    private DcMotorEx intakeMotorRight   = null;
    private DcMotorEx shooterMotorTop    = null;
    private DcMotorEx shooterMotorBottom = null;
    private Servo     rampServoLeft      = null;
    private Servo     rampServoRight     = null;
    private Servo     gateServo          = null;
    private IMU       imu                = null;

    private TwoWheelOdometry odometry = null;
    private double startDelaySec = 0.0;

    @Override
    public void runOpMode() {

        // Enable Bulk Caching on both side-mounted REV Hubs
        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // 1. Hardware Mapping
        leftFrontDrive   = hardwareMap.get(DcMotorEx.class, "left_front_drive");
        rightFrontDrive  = hardwareMap.get(DcMotorEx.class, "right_front_drive");
        leftBackDrive    = hardwareMap.get(DcMotorEx.class, "left_back_drive");
        rightBackDrive   = hardwareMap.get(DcMotorEx.class, "right_back_drive");

        try { intakeMotorLeft    = hardwareMap.get(DcMotorEx.class, "intake_motor_left"); }    catch (Exception ignored) {}
        try { intakeMotorRight   = hardwareMap.get(DcMotorEx.class, "intake_motor_right"); }   catch (Exception ignored) {}
        try { shooterMotorTop    = hardwareMap.get(DcMotorEx.class, "shooter_motor_top"); }    catch (Exception ignored) {}
        try { shooterMotorBottom = hardwareMap.get(DcMotorEx.class, "shooter_motor_bottom"); } catch (Exception ignored) {}

        try { rampServoLeft  = hardwareMap.get(Servo.class, "ramp_servo_left"); }  catch (Exception ignored) {}
        try { rampServoRight = hardwareMap.get(Servo.class, "ramp_servo_right"); } catch (Exception ignored) {}
        try { gateServo      = hardwareMap.get(Servo.class, "gate_servo"); }       catch (Exception ignored) {}

        // 2. Motor & Servo Directions
        leftFrontDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotorSimple.Direction.FORWARD);

        if (intakeMotorLeft != null)  intakeMotorLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        if (intakeMotorRight != null) intakeMotorRight.setDirection(DcMotorSimple.Direction.REVERSE);

        // Dual Vertical Flywheel Motors (Opposing sides -> one FORWARD, one REVERSE so both launch outward)
        if (shooterMotorTop != null)    shooterMotorTop.setDirection(DcMotorSimple.Direction.FORWARD);
        if (shooterMotorBottom != null) shooterMotorBottom.setDirection(DcMotorSimple.Direction.REVERSE);

        if (rampServoLeft != null)  rampServoLeft.setDirection(Servo.Direction.REVERSE);
        if (rampServoRight != null) rampServoRight.setDirection(Servo.Direction.FORWARD);

        // 3. Drive Motors use BRAKE in Auto; Shooter uses RUN_USING_ENCODER + FLOAT
        DcMotorEx[] driveMotors = {leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive};
        for (DcMotorEx motor : driveMotors) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        if (shooterMotorTop != null) {
            shooterMotorTop.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            shooterMotorTop.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            shooterMotorTop.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        if (shooterMotorBottom != null) {
            shooterMotorBottom.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            shooterMotorBottom.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            shooterMotorBottom.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        // 4. Initialize Side-Mounted IMU & 2-Wheel Odometry
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        )));
        odometry = new TwoWheelOdometry(leftFrontDrive, rightFrontDrive, imu);

        // Initial Servo Positions (Ramp stowed UP, Stopper Gate actively held CLOSED)
        setRampPosition(RAMP_RAISED_POS);
        if (gateServo != null) {
            if (gateServo instanceof PwmControl) {
                ((PwmControl) gateServo).setPwmEnable();
            }
            gateServo.setPosition(GATE_CLOSED_POS);
        }

        // Pre-Match Start Delay Selector (Either Controller 1 or Controller 2 D-Pad Up/Down)
        boolean dpadUpPrev = false;
        boolean dpadDownPrev = false;
        while (!isStarted() && !isStopRequested()) {
            // Keep commanding ramp stowed & gate closed during Init
            setRampPosition(RAMP_RAISED_POS);
            if (gateServo != null) gateServo.setPosition(GATE_CLOSED_POS);

            boolean dpadUp   = gamepad1.dpad_up || gamepad2.dpad_up;
            boolean dpadDown = gamepad1.dpad_down || gamepad2.dpad_down;

            if (dpadUp && !dpadUpPrev) {
                startDelaySec = Math.min(startDelaySec + 1.0, 10.0);
            }
            if (dpadDown && !dpadDownPrev) {
                startDelaySec = Math.max(startDelaySec - 1.0, 0.0);
            }
            dpadUpPrev = dpadUp;
            dpadDownPrev = dpadDown;

            telemetry.addData("Status", "Initialized - Ramp Stowed UP (%.3f), Shooter & Odo Ready", RAMP_RAISED_POS);
            telemetry.addData("Start Delay (P1/P2 D-Pad)", "%.1f sec", startDelaySec);
            telemetry.addData("Shooter Target", "%.0f TPS (%.0f RPM)",
                    SHOOTER_TARGET_TPS, (SHOOTER_TARGET_TPS / SHOOTER_TICKS_PER_REV) * 60.0);
            telemetry.addData("Stabilize Wait", "%.1f sec after spin-up", SPINUP_SETTLE_MS / 1000.0);
            telemetry.update();
        }

        if (opModeIsActive()) {
            odometry.resetPose(0.0, 0.0, 0.0);

            if (startDelaySec > 0) {
                sleep((long) (startDelaySec * 1000));
            }

            // Step 1: KEEP RAMP STOWED UP, HOLD GATE CLOSED, spin up, and wait 2 seconds to stabilize
            setRampPosition(RAMP_RAISED_POS);
            if (gateServo != null) gateServo.setPosition(GATE_CLOSED_POS);
            setShooterVelocity(SHOOTER_TARGET_TPS);

            waitForShooterReady(SHOOTER_TARGET_TPS, SHOOTER_TOLERANCE_TPS, SPINUP_SETTLE_MS, SPINUP_TIMEOUT_MS);

            // Step 2: Flywheels are stabilized at speed -> NOW open Axon stopper gate and feed
            if (gateServo != null) gateServo.setPosition(GATE_OPEN_POS);
            setIntakePower(INTAKE_POWER);
            sleep(FEED_DURATION_MS);

            // Step 3: Close gate, stop intake & flywheels, keep ramp stowed UP
            if (gateServo != null) gateServo.setPosition(GATE_CLOSED_POS);
            setIntakePower(0.0);
            setShooterVelocity(0.0);
            setRampPosition(RAMP_RAISED_POS);
            sleep(300);

            // Step 4: Odometry-guided move to park/scoring position (3.5s safety timeout)
            driveToPose(TARGET_PARK_X, TARGET_PARK_Y, 0.0, 0.45, 3.5);

            telemetry.addData("Status", "Autonomous Complete");
            telemetry.addData("Final Pose", "X: %.1f mm | Y: %.1f mm | H: %.1f deg",
                    odometry.getXMm(), odometry.getYMm(), odometry.getHeadingDeg());
            telemetry.update();
        }
    }

    /**
     * Continuously holds the stopper gate closed until both flywheel encoders hold target velocity
     * within tolerance for settleMs (2000ms), or until timeoutMs elapses.
     */
    private void waitForShooterReady(double targetTps, double toleranceTps, long settleMs, long timeoutMs) {
        double startTime = getRuntime();
        double atSpeedStart = -1.0;

        while (opModeIsActive() && ((getRuntime() - startTime) * 1000.0 < timeoutMs)) {
            if (gateServo != null) gateServo.setPosition(GATE_CLOSED_POS);

            double topTps = (shooterMotorTop != null) ? shooterMotorTop.getVelocity() : targetTps;
            double botTps = (shooterMotorBottom != null) ? shooterMotorBottom.getVelocity() : targetTps;

            boolean topReady = Math.abs(topTps - targetTps) <= toleranceTps;
            boolean botReady = Math.abs(botTps - targetTps) <= toleranceTps;

            double heldMs = 0.0;
            if (topReady && botReady) {
                if (atSpeedStart < 0) {
                    atSpeedStart = getRuntime();
                } else {
                    heldMs = (getRuntime() - atSpeedStart) * 1000.0;
                    if (heldMs >= settleMs) {
                        break;
                    }
                }
            } else {
                atSpeedStart = -1.0;
            }

            telemetry.addData("Auto Step", atSpeedStart < 0
                    ? "Spinning Up (Gate HOLDING SHUT)"
                    : "Stabilizing Speed (Gate HOLDING SHUT)");
            telemetry.addData("Target", "%.0f TPS", targetTps);
            telemetry.addData("Top / Bot", "%.0f / %.0f TPS", topTps, botTps);
            telemetry.addData("Stabilize Timer", "%.2f / %.2f sec", heldMs / 1000.0, settleMs / 1000.0);
            telemetry.update();
        }
    }

    private void driveToPose(double targetXMm, double targetYMm, double targetHeadingDeg,
                             double maxSpeed, double timeoutSec) {
        double startTime = getRuntime();

        while (opModeIsActive() && (getRuntime() - startTime < timeoutSec)) {
            if (gateServo != null) gateServo.setPosition(GATE_CLOSED_POS);
            odometry.update();

            double errX = targetXMm - odometry.getXMm();
            double errY = targetYMm - odometry.getYMm();
            double errH = getAngleError(targetHeadingDeg, odometry.getHeadingDeg());

            if (Math.hypot(errX, errY) < POS_TOLERANCE && Math.abs(errH) < ANG_TOLERANCE) {
                break;
            }

            // Convert global field error into robot-centric movement commands
            double headingRad = Math.toRadians(odometry.getHeadingDeg());
            double robotErrX = errX * Math.cos(-headingRad) - errY * Math.sin(-headingRad);
            double robotErrY = errX * Math.sin(-headingRad) + errY * Math.cos(-headingRad);

            double vx = clamp(robotErrX * KP_TRANSLATE, -maxSpeed, maxSpeed);
            double vy = clamp(robotErrY * KP_TRANSLATE, -maxSpeed, maxSpeed);
            double vr = clamp(errH * KP_HEADING, -maxSpeed, maxSpeed);

            double fl = vx + vy + vr;
            double bl = vx - vy + vr;
            double fr = vx - vy - vr;
            double br = vx + vy - vr;

            double maxMag = Math.max(Math.max(Math.abs(fl), Math.abs(bl)),
                    Math.max(Math.abs(fr), Math.abs(br)));
            if (maxMag > maxSpeed) {
                fl = (fl / maxMag) * maxSpeed;
                bl = (bl / maxMag) * maxSpeed;
                fr = (fr / maxMag) * maxSpeed;
                br = (br / maxMag) * maxSpeed;
            }

            leftFrontDrive.setPower(fl);
            leftBackDrive.setPower(bl);
            rightFrontDrive.setPower(fr);
            rightBackDrive.setPower(br);

            telemetry.addData("Target Pose", "X:%.0f Y:%.0f H:%.0f", targetXMm, targetYMm, targetHeadingDeg);
            telemetry.addData("Current Pose", "X:%.1f Y:%.1f H:%.1f",
                    odometry.getXMm(), odometry.getYMm(), odometry.getHeadingDeg());
            telemetry.update();
        }

        leftFrontDrive.setPower(0.0);
        leftBackDrive.setPower(0.0);
        rightFrontDrive.setPower(0.0);
        rightBackDrive.setPower(0.0);
    }

    private double getAngleError(double target, double current) {
        double error = target - current;
        while (error > 180.0)  error -= 360.0;
        while (error < -180.0) error += 360.0;
        return error;
    }

    private double clamp(double val, double min, double max) {
        return Math.max(min, Math.min(max, val));
    }

    private void setRampPosition(double pos) {
        if (rampServoLeft != null)  rampServoLeft.setPosition(pos);
        if (rampServoRight != null) rampServoRight.setPosition(pos);
    }

    private void setIntakePower(double power) {
        if (intakeMotorLeft != null)  intakeMotorLeft.setPower(power);
        if (intakeMotorRight != null) intakeMotorRight.setPower(power);
    }

    private void setShooterVelocity(double ticksPerSec) {
        if (shooterMotorTop != null)    shooterMotorTop.setVelocity(ticksPerSec);
        if (shooterMotorBottom != null) shooterMotorBottom.setVelocity(ticksPerSec);
    }
}
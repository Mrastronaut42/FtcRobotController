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

    // Pre-Match Selection Enums (changed with P1/P2 X, Y, B buttons during Init)
    private enum AllianceColor { RED, BLUE }
    private enum StartSide     { LEFT, RIGHT }

    // Servo Positions (Match TeleOp_Mecanum: 0.625 = fully stowed, 0.535 = deployed)
    private static final double RAMP_RAISED_POS   = 0.625; // Stowed UP
    private static final double RAMP_DEPLOYED_POS = 0.535; // Deployed DOWN (unused in auto)
    private static final double GATE_CLOSED_POS   = 0.25;
    private static final double GATE_OPEN_POS     = 0.65;

    // goBILDA 5000-0002-4008 Encoder Constants (Match TeleOp_Mecanum)
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double SHOOTER_TARGET_TPS    = 950.0; // ~2036 RPM
    private static final double SHOOTER_LOWER_TOL_TPS = 30.0;  // Initial spin-up min = 920 TPS
    private static final double SHOOTER_UPPER_TOL_TPS = 30.0;  // Initial spin-up max = 980 TPS
    private static final long   SPINUP_SETTLE_MS      = 450;   // Hold steady 0.45s before ball #1
    private static final long   SPINUP_TIMEOUT_MS     = 3500;  // Safety fallback

    // Consistent 4-Ball Pulse Feed Timing (fast + RPM recovery between shots)
    private static final double INTAKE_POWER    = 1.0;
    private static final int    NUM_BALLS       = 4;
    private static final long   PULSE_ON_MS     = 280; // Gate open + 100% intake per ball
    private static final long   PULSE_PAUSE_MS  = 500; // Gate closed + intake OFF for flywheel recovery

    // Hard Match-Clock Budget (leaves generous time to drive to Loading Zone)
    private static final double AUTO_TOTAL_SEC   = 30.0;
    private static final double PARK_RESERVE_SEC = 10.5;

    // Odometry P-Controller Gains
    private static final double KP_TRANSLATE   = 0.0028;
    private static final double KP_HEADING     = 0.030;
    private static final double POS_TOLERANCE  = 20.0; // +/- 20mm
    private static final double ANG_TOLERANCE  = 2.0;  // +/- 2 degrees

    // =========================================================================
    // OFFICIAL BIOBUZZ LOADING ZONE PATH (1 foam tile = 609.6 mm / 24 in)
    // Start: 3rd tile in against wall facing Hive (Red: audience wall, Blue: rear wall)
    // Loading Zone (23" x 11" taped box): Red = A5, Blue = F2 (on alliance side wall)
    // =========================================================================
    private static final double LEAVE_WALL_X          = 200.0;  // Step 4A: ~8 in off wall (clears wall, misses Hive)
    private static final double STRAFE_TO_SIDE_WALL_Y = 1220.0; // Step 4B: ~2 tiles to alliance side wall lane
    private static final double DOWN_WALL_TO_ZONE_X   = 2100.0; // Step 4C: ~3.5 tiles down side wall to A5 / F2

    // Mirror signs for Red vs Blue (facing Hive: +Y = left, -Y = right)
    // Flip a sign ONLY if that alliance strafes away from its own alliance wall
    private static final double RED_SIDE_SIGN  =  1.0; // Facing up from audience wall -> Red wall (A) is LEFT (+Y)
    private static final double BLUE_SIDE_SIGN =  1.0; // Facing down from rear wall -> Blue wall (F) is LEFT (+Y)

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

    // Init Selection State
    private AllianceColor alliance      = AllianceColor.RED;
    private StartSide     startSide     = StartSide.LEFT;
    private boolean       parkOnly      = false;
    private double        startDelaySec = 0.0;

    @Override
    public void runOpMode() {

        // Enable Bulk Caching on both side-mounted REV Hubs
        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // 1. Hardware Mapping (No movement commands sent)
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

        // 2. Motor & Servo Directions (Software-only, no movement)
        leftFrontDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotorSimple.Direction.FORWARD);

        if (intakeMotorLeft != null)  intakeMotorLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        if (intakeMotorRight != null) intakeMotorRight.setDirection(DcMotorSimple.Direction.REVERSE);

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

        // 4. Initialize Side-Mounted IMU & 2-Wheel Odometry (No movement)
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        )));
        odometry = new TwoWheelOdometry(leftFrontDrive, rightFrontDrive, imu);

        // Pre-Match Selector Loop: TELEMETRY ONLY — ZERO motor or servo commands
        boolean xPrev = false, yPrev = false, bPrev = false;
        boolean dpadUpPrev = false, dpadDownPrev = false;

        while (!isStarted() && !isStopRequested()) {
            boolean xBtn     = gamepad1.x || gamepad2.x;
            boolean yBtn     = gamepad1.y || gamepad2.y;
            boolean bBtn     = gamepad1.b || gamepad2.b;
            boolean dpadUp   = gamepad1.dpad_up || gamepad2.dpad_up;
            boolean dpadDown = gamepad1.dpad_down || gamepad2.dpad_down;

            if (xBtn && !xPrev) {
                alliance = (alliance == AllianceColor.RED) ? AllianceColor.BLUE : AllianceColor.RED;
            }
            if (yBtn && !yPrev) {
                startSide = (startSide == StartSide.LEFT) ? StartSide.RIGHT : StartSide.LEFT;
            }
            if (bBtn && !bPrev) {
                parkOnly = !parkOnly;
            }
            if (dpadUp && !dpadUpPrev) {
                startDelaySec = Math.min(startDelaySec + 1.0, 10.0);
            }
            if (dpadDown && !dpadDownPrev) {
                startDelaySec = Math.max(startDelaySec - 1.0, 0.0);
            }

            xPrev = xBtn;
            yPrev = yBtn;
            bPrev = bBtn;
            dpadUpPrev = dpadUp;
            dpadDownPrev = dpadDown;

            double strafeY = getParkStrafeY(alliance);

            telemetry.addData("Status", "Initialized (No actuators powered during Init)");
            telemetry.addData("Alliance (X)", alliance);
            telemetry.addData("Start Side (Y)", startSide);
            telemetry.addData("Auto Mode (B)", parkOnly ? "PARK ONLY" : "SHOOT + PARK");
            telemetry.addData("Start Delay (D-Pad U/D)", "%.1f sec", startDelaySec);
            telemetry.addData("Park Path", "Fwd %.0f -> Strafe %.0f -> Fwd %.0f mm",
                    LEAVE_WALL_X, strafeY, DOWN_WALL_TO_ZONE_X);
            telemetry.addData("Feed Mode", "PULSE (%d balls: %dms ON / %dms PAUSE)",
                    NUM_BALLS, PULSE_ON_MS, PULSE_PAUSE_MS);
            telemetry.update();
        }

        if (opModeIsActive()) {
            double autoStartTime = getRuntime();
            double shootDeadline = autoStartTime + (AUTO_TOTAL_SEC - PARK_RESERVE_SEC);
            double shootElapsedSec = 0.0;
            odometry.resetPose(0.0, 0.0, 0.0);

            if (startDelaySec > 0) {
                sleep((long) (startDelaySec * 1000));
            }

            // Enable servo PWM holding torque ONLY AFTER Play is pressed
            if (gateServo != null) {
                if (gateServo instanceof PwmControl) {
                    ((PwmControl) gateServo).setPwmEnable();
                }
                gateServo.setPosition(GATE_CLOSED_POS);
            }
            setRampPosition(RAMP_RAISED_POS);

            if (!parkOnly && getRuntime() < shootDeadline) {
                double shootStart = getRuntime();

                // Step 1: Spin up and stabilize before ball #1
                setShooterVelocity(SHOOTER_TARGET_TPS);
                waitForShooterReady(SHOOTER_TARGET_TPS, SHOOTER_LOWER_TOL_TPS,
                        SHOOTER_UPPER_TOL_TPS, SPINUP_SETTLE_MS, SPINUP_TIMEOUT_MS, shootDeadline);

                // Step 2: Consistent 4-ball pulse feed (fast recovery between shots)
                pulseFeedBalls(SHOOTER_TARGET_TPS, NUM_BALLS, PULSE_ON_MS, PULSE_PAUSE_MS, shootDeadline);

                // Step 3: Close gate, stop intake & flywheels, keep ramp stowed UP
                if (gateServo != null) gateServo.setPosition(GATE_CLOSED_POS);
                setIntakePower(0.0);
                setShooterVelocity(0.0);
                setRampPosition(RAMP_RAISED_POS);
                shootElapsedSec = getRuntime() - shootStart;
                sleep(150);
            }

            // Step 4: 3-Step Path to Official LOADING ZONE (Red A5 / Blue F2)
            double strafeY = getParkStrafeY(alliance);

            // Step 4A: Pull ~8 in off wall (3-pt LEAVE, well short of Hive frame)
            driveToPose(LEAVE_WALL_X, 0.0, 0.0, 0.50, 2.0);

            // Step 4B: Strafe ~2 tiles sideways to alliance side wall lane
            driveToPose(LEAVE_WALL_X, strafeY, 0.0, 0.65, 3.5);

            // Step 4C: Drive down the side wall into the 23" x 11" LOADING ZONE (5-pt PARK)
            driveToPose(DOWN_WALL_TO_ZONE_X, strafeY, 0.0, 0.70, 4.5);

            telemetry.addData("Status", "Autonomous Complete (Parked in Loading Zone)");
            telemetry.addData("Selected", "%s", alliance);
            telemetry.addData("Shoot Elapsed", "%.2f sec", shootElapsedSec);
            telemetry.addData("Total Elapsed", "%.1f sec", getRuntime() - autoStartTime);
            telemetry.addData("Final Pose", "X: %.1f mm | Y: %.1f mm | H: %.1f deg",
                    odometry.getXMm(), odometry.getYMm(), odometry.getHeadingDeg());
            telemetry.update();
        }
    }

    private double getParkStrafeY(AllianceColor color) {
        return (color == AllianceColor.RED ? RED_SIDE_SIGN : BLUE_SIDE_SIGN) * STRAFE_TO_SIDE_WALL_Y;
    }

    private void waitForShooterReady(double targetTps, double lowerTolTps, double upperTolTps,
                                     long settleMs, long timeoutMs, double deadlineSec) {
        double startTime = getRuntime();
        double atSpeedStart = -1.0;

        double minTps = targetTps - lowerTolTps;
        double maxTps = targetTps + upperTolTps;

        while (opModeIsActive()
                && ((getRuntime() - startTime) * 1000.0 < timeoutMs)
                && getRuntime() < deadlineSec) {

            setShooterVelocity(targetTps);
            if (gateServo != null) gateServo.setPosition(GATE_CLOSED_POS);

            double topTps = (shooterMotorTop != null) ? shooterMotorTop.getVelocity() : targetTps;
            double botTps = (shooterMotorBottom != null) ? shooterMotorBottom.getVelocity() : targetTps;

            boolean inBand = (topTps >= minTps && topTps <= maxTps)
                    && (botTps >= minTps && botTps <= maxTps);

            double heldMs = 0.0;
            if (inBand) {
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
                    ? "Spinning Up (Gate CLOSED)"
                    : "Stabilizing in Band (Gate CLOSED)");
            telemetry.addData("Target Band", "%.0f to %.0f TPS", minTps, maxTps);
            telemetry.addData("Top / Bot", "%.0f / %.0f TPS", topTps, botTps);
            telemetry.addData("Stabilize Timer", "%.2f / %.2f sec", heldMs / 1000.0, settleMs / 1000.0);
            telemetry.update();
        }
    }

    private void pulseFeedBalls(double targetTps, int numBalls, long pulseOnMs,
                                long pauseMs, double deadlineSec) {
        for (int i = 1; i <= numBalls && opModeIsActive() && getRuntime() < deadlineSec; i++) {
            double pulseStart = getRuntime();
            while (opModeIsActive()
                    && ((getRuntime() - pulseStart) * 1000.0 < pulseOnMs)
                    && getRuntime() < deadlineSec) {
                setShooterVelocity(targetTps);
                if (gateServo != null) gateServo.setPosition(GATE_OPEN_POS);
                setIntakePower(INTAKE_POWER);

                telemetry.addData("Auto Step", "PULSING BALL %d / %d (GATE OPEN)", i, numBalls);
                telemetry.addData("Top / Bot", "%.0f / %.0f TPS",
                        shooterMotorTop != null ? shooterMotorTop.getVelocity() : 0,
                        shooterMotorBottom != null ? shooterMotorBottom.getVelocity() : 0);
                telemetry.update();
            }

            if (i < numBalls) {
                double pauseStart = getRuntime();
                while (opModeIsActive()
                        && ((getRuntime() - pauseStart) * 1000.0 < pauseMs)
                        && getRuntime() < deadlineSec) {
                    setShooterVelocity(targetTps);
                    if (gateServo != null) gateServo.setPosition(GATE_CLOSED_POS);
                    setIntakePower(0.0);

                    telemetry.addData("Auto Step", "RECOVERING AFTER BALL %d (GATE CLOSED)", i);
                    telemetry.addData("Top / Bot", "%.0f / %.0f TPS",
                            shooterMotorTop != null ? shooterMotorTop.getVelocity() : 0,
                            shooterMotorBottom != null ? shooterMotorBottom.getVelocity() : 0);
                    telemetry.update();
                }
            }
        }

        if (gateServo != null) gateServo.setPosition(GATE_CLOSED_POS);
        setIntakePower(0.0);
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

            double headingRad = Math.toRadians(odometry.getHeadingDeg());
            double robotErrX = errX * Math.cos(-headingRad) - errY * Math.sin(-headingRad);
            double robotErrY = errX * Math.sin(-headingRad) + errY * Math.cos(-headingRad);

            double forward     = clamp( robotErrX * KP_TRANSLATE, -maxSpeed, maxSpeed);
            double strafeRight = clamp(-robotErrY * KP_TRANSLATE, -maxSpeed, maxSpeed);
            double turnCW      = clamp(-errH      * KP_HEADING,   -maxSpeed, maxSpeed);

            double fl = forward + strafeRight + turnCW;
            double bl = forward - strafeRight + turnCW;
            double fr = forward - strafeRight - turnCW;
            double br = forward + strafeRight - turnCW;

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
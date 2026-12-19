package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import java.util.List;

@TeleOp(name = "TeleOp_Mecanum", group = "TeleOp")
public class TeleOp_Mecanum extends LinearOpMode {

    // Servo Positions (Tuned with RampServoTuner: 0.625 = fully stowed, 0.535 = deployed)
    private static final double RAMP_RAISED_POS   = 0.625; // Front flower ramp stowed UP
    private static final double RAMP_DEPLOYED_POS = 0.535; // Front flower ramp deployed DOWN
    private static final double GATE_CLOSED_POS   = 0.25;  // Axon stopper gate blocking ball before flywheel
    private static final double GATE_OPEN_POS     = 0.65;  // Axon stopper gate open for shooting

    // goBILDA 5000-0002-4008 Encoder Constants (28 ticks/rev)
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double SHOOTER_DEFAULT_TPS   = 950.0;   // ~2036 RPM
    private static final double SHOOTER_STEP_TPS      = 50.0;    // ~107 RPM per D-Pad tap
    private static final double SHOOTER_MIN_TPS       = 300.0;   // Safety floor (~643 RPM)
    private static final double SHOOTER_MAX_TPS       = 2500.0;  // Safety ceiling (~5357 RPM)
    private static final double SHOOTER_REVERSE_TPS   = -650.0;  // Reverse jam-clear
    private static final double SHOOTER_TOLERANCE_TPS = 80.0;    // Considered "AT SPEED" within +/- 80 TPS

    // Dual 3:1 Geared Intake Power Settings
    private static final double INTAKE_IN_POWER  = 1.0;
    private static final double INTAKE_OUT_POWER = -1.0;

    // Driver Feel Tuning (Controller 1)
    private static final double STICK_DEADZONE = 0.08;
    private static final double MAX_TURN_SPEED = 0.80;

    // Driver Mode State (Defaults to 2-Driver; press P1 Back to toggle)
    private boolean singleDriverMode = false;
    private boolean p1BackPrevious   = false;

    // Mechanism State Variables
    private boolean rampDeployed         = false;
    private boolean bButtonPrevious      = false;
    private boolean gateOpen             = false;
    private boolean yButtonPrevious      = false;
    private boolean dpadLeftPrevious     = false;
    private boolean dpadRightPrevious    = false;
    private double  liveShooterTargetTps = SHOOTER_DEFAULT_TPS;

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

    private TwoWheelOdometry odometry = null;

    @Override
    public void runOpMode() {

        // Enable Bulk Caching on both side-mounted REV Hubs for fast loop times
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

        // Dual Intake Motors (Mounted on opposite sides of center tower)
        if (intakeMotorLeft != null)  intakeMotorLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        if (intakeMotorRight != null) intakeMotorRight.setDirection(DcMotorSimple.Direction.REVERSE);

        // Dual Vertical Flywheel Motors (Opposing sides -> one FORWARD, one REVERSE so both launch outward)
        if (shooterMotorTop != null)    shooterMotorTop.setDirection(DcMotorSimple.Direction.FORWARD);
        if (shooterMotorBottom != null) shooterMotorBottom.setDirection(DcMotorSimple.Direction.REVERSE);

        // Dual Flower Ramp Servos (Mirrored left/right belt drives)
        if (rampServoLeft != null)  rampServoLeft.setDirection(Servo.Direction.REVERSE);
        if (rampServoRight != null) rampServoRight.setDirection(Servo.Direction.FORWARD);

        // 3. Configure Run Modes & ZeroPowerBehavior
        DcMotorEx[] driveMotors = {leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive};
        for (DcMotorEx motor : driveMotors) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        if (intakeMotorLeft != null) {
            intakeMotorLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            intakeMotorLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        if (intakeMotorRight != null) {
            intakeMotorRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            intakeMotorRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        // Shooter uses RUN_USING_ENCODER for closed-loop velocity PID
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

        // Optional Odometry Telemetry Tracking (Uses leftFrontDrive & rightFrontDrive encoder ports)
        try {
            IMU imu = hardwareMap.get(IMU.class, "imu");
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                    RevHubOrientationOnRobot.UsbFacingDirection.UP
            )));
            odometry = new TwoWheelOdometry(leftFrontDrive, rightFrontDrive, imu);
        } catch (Exception ignored) {}

        // 4. Initial Servo States & Force PWM Holding Torque Enabled on Gate Servo
        liveShooterTargetTps = SHOOTER_DEFAULT_TPS;
        setRampPosition(RAMP_RAISED_POS);
        if (gateServo != null) {
            if (gateServo instanceof PwmControl) {
                ((PwmControl) gateServo).setPwmEnable();
            }
            gateServo.setPosition(GATE_CLOSED_POS);
        }

        // Allow toggling 1-Driver / 2-Driver Mode right from Init while holding ramp stowed
        while (!isStarted() && !isStopRequested()) {
            setRampPosition(RAMP_RAISED_POS); // Continuously hold ramp stowed at 0.625 during Init

            if (gamepad1.back && !p1BackPrevious) {
                singleDriverMode = !singleDriverMode;
            }
            p1BackPrevious = gamepad1.back;

            telemetry.addData("Status", "TeleOp Ready (Ramp Stowed at %.3f)", RAMP_RAISED_POS);
            telemetry.addData("Driver Mode (P1 Back)", singleDriverMode ? "1-DRIVER (P1 does all)" : "2-DRIVER (P1 + P2)");
            telemetry.addData("P1 Drive", "L-Stick Drive | R-Stick Turn | X Slow (2-Driver) | Start Reset Odo");
            telemetry.addData("Operator Controls", "X Shoot (Gate+Intake) | RB Rev | DPad L/R RPM | LT/LB Intake | Y Gate | B/DPad U/D Ramp");
            telemetry.update();
        }

        while (opModeIsActive()) {

            // Toggle between 1-Driver and 2-Driver mode with Controller 1 Back button
            if (gamepad1.back && !p1BackPrevious) {
                singleDriverMode = !singleDriverMode;
                Gamepad nextOp = singleDriverMode ? gamepad1 : gamepad2;
                bButtonPrevious   = nextOp.b;
                yButtonPrevious   = nextOp.y;
                dpadLeftPrevious  = nextOp.dpad_left;
                dpadRightPrevious = nextOp.dpad_right;
            }
            p1BackPrevious = gamepad1.back;

            // Assign active operator controller based on selected mode
            Gamepad operator = singleDriverMode ? gamepad1 : gamepad2;

            if (odometry != null) {
                odometry.update();
                if (gamepad1.start) {
                    odometry.resetPose(0.0, 0.0, 0.0);
                }
            }

            // =================================================================
            // CONTROLLER 1 (gamepad1): Driving (Robot-Centric, FLOAT Coast)
            // =================================================================
            double rawY  = applyDeadzone(-gamepad1.left_stick_y, STICK_DEADZONE);
            double rawX  = applyDeadzone( gamepad1.left_stick_x, STICK_DEADZONE);
            double rawRx = applyDeadzone( gamepad1.right_stick_x, STICK_DEADZONE);

            double y  = 0.5 * rawY + 0.5 * (rawY * rawY * rawY);
            double x  = 0.5 * rawX + 0.5 * (rawX * rawX * rawX);
            double rx = Math.copySign(rawRx * rawRx, rawRx) * MAX_TURN_SPEED;

            // Slow mode only on P1 X in 2-Driver mode (in 1-Driver mode, X is Shoot)
            double speedScale = (!singleDriverMode && gamepad1.x) ? 0.45 : 1.0;

            double rawFL = y + x + rx;
            double rawBL = y - x + rx;
            double rawFR = y - x - rx;
            double rawBR = y + x - rx;

            double denominator = Math.max(
                    Math.max(Math.abs(rawFL), Math.abs(rawBL)),
                    Math.max(Math.abs(rawFR), Math.abs(rawBR))
            );
            denominator = Math.max(denominator, 1.0);

            leftFrontDrive.setPower((rawFL / denominator) * speedScale);
            leftBackDrive.setPower((rawBL / denominator) * speedScale);
            rightFrontDrive.setPower((rawFR / denominator) * speedScale);
            rightBackDrive.setPower((rawBR / denominator) * speedScale);

            // =================================================================
            // OPERATOR (gamepad2 in 2-Driver, gamepad1 in 1-Driver): Mechanisms
            // =================================================================

            // 1. Live Shooter Target RPM Adjustment (D-Pad Left/Right)
            if (operator.dpad_right && !dpadRightPrevious) {
                liveShooterTargetTps = Math.min(liveShooterTargetTps + SHOOTER_STEP_TPS, SHOOTER_MAX_TPS);
            }
            if (operator.dpad_left && !dpadLeftPrevious) {
                liveShooterTargetTps = Math.max(liveShooterTargetTps - SHOOTER_STEP_TPS, SHOOTER_MIN_TPS);
            }
            // Reset RPM: Back in 2-Driver mode, Left Stick Click (L3) in 1-Driver mode
            boolean resetRpmPressed = singleDriverMode ? operator.left_stick_button : operator.back;
            if (resetRpmPressed) {
                liveShooterTargetTps = SHOOTER_DEFAULT_TPS;
            }
            dpadRightPrevious = operator.dpad_right;
            dpadLeftPrevious  = operator.dpad_left;

            // 2. Front Flower Ramp (Press B to toggle; D-Pad Down = Deploy, D-Pad Up = Stow)
            if (operator.b && !bButtonPrevious) {
                rampDeployed = !rampDeployed;
            }
            bButtonPrevious = operator.b;

            if (operator.dpad_down) rampDeployed = true;
            if (operator.dpad_up)   rampDeployed = false;

            // 3. Manual Gate Toggle (Press Y to toggle Open/Closed)
            if (operator.y && !yButtonPrevious) {
                gateOpen = !gateOpen;
            }
            yButtonPrevious = operator.y;

            // 4. Shooter Idles at Target RPM the Whole Match (RB reverses for jam-clear)
            double commandedTps = operator.right_bumper ? SHOOTER_REVERSE_TPS : liveShooterTargetTps;

            // 5. Shoot Button (Hold X): Opens gate and runs intake ONLY — does not move ramp
            double intakePower = 0.0;
            boolean activeGateOpen = gateOpen;

            if (operator.x) {
                activeGateOpen = true;
                intakePower = INTAKE_IN_POWER;
            } else {
                // Manual Intake ONLY (Hold Left Trigger = IN, Hold Left Bumper = OUT) — does not move ramp
                if (operator.left_trigger > 0.1) {
                    intakePower = INTAKE_IN_POWER;
                } else if (operator.left_bumper) {
                    intakePower = INTAKE_OUT_POWER;
                }
            }

            // Apply Mechanism Outputs
            setRampPosition(rampDeployed ? RAMP_DEPLOYED_POS : RAMP_RAISED_POS);
            setIntakePower(intakePower);
            if (gateServo != null) {
                gateServo.setPosition(activeGateOpen ? GATE_OPEN_POS : GATE_CLOSED_POS);
            }
            setShooterVelocity(commandedTps);

            // Read Current Flywheel Velocities for Telemetry
            double topTps = (shooterMotorTop != null) ? shooterMotorTop.getVelocity() : 0.0;
            double botTps = (shooterMotorBottom != null) ? shooterMotorBottom.getVelocity() : 0.0;
            double topRpm = (topTps / SHOOTER_TICKS_PER_REV) * 60.0;
            double botRpm = (botTps / SHOOTER_TICKS_PER_REV) * 60.0;
            boolean atSpeed = commandedTps > 0
                    && Math.abs(topTps - commandedTps) <= SHOOTER_TOLERANCE_TPS
                    && Math.abs(botTps - commandedTps) <= SHOOTER_TOLERANCE_TPS;

            // Telemetry
            telemetry.addData("Driver Mode (P1 Back)", singleDriverMode ? "1-DRIVER (SOLO)" : "2-DRIVER (TEAM)");
            telemetry.addData("Drive Speed", (!singleDriverMode && gamepad1.x) ? "SLOW (45%)" : "NORMAL (100%)");
            telemetry.addData("Shoot (Op X)", operator.x ? "FIRING (GATE OPEN + INTAKE ON)" : "READY");
            telemetry.addData("Live Setpoint", "%.0f TPS (%.0f RPM)",
                    liveShooterTargetTps, (liveShooterTargetTps / SHOOTER_TICKS_PER_REV) * 60.0);
            telemetry.addData("Top / Bot Actual", "%.0f / %.0f TPS", topTps, botTps);
            telemetry.addData("Top / Bot RPM", "%.0f / %.0f RPM", topRpm, botRpm);
            telemetry.addData("AT SPEED", atSpeed ? "YES - READY" : "NO");
            telemetry.addData("Stopper Gate", activeGateOpen ? "OPEN" : "HOLDING SHUT");
            telemetry.addData("Flower Ramp", rampDeployed ? "DEPLOYED (" + RAMP_DEPLOYED_POS + ")" : "STOWED (" + RAMP_RAISED_POS + ")");
            if (odometry != null) {
                telemetry.addData("Odometry Pose", "X: %.1f mm | Y: %.1f mm | H: %.1f deg",
                        odometry.getXMm(), odometry.getYMm(), odometry.getHeadingDeg());
            }
            telemetry.update();
        }
    }

    private double applyDeadzone(double value, double deadzone) {
        if (Math.abs(value) < deadzone) return 0.0;
        return (value - Math.copySign(deadzone, value)) / (1.0 - deadzone);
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
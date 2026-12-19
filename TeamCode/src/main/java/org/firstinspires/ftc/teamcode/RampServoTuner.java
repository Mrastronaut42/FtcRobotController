package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "RampServoTuner", group = "Test")
public class RampServoTuner extends LinearOpMode {

    private Servo rampServoLeft  = null;
    private Servo rampServoRight = null;

    private double pos = 0.50; // Start at neutral center
    private boolean leftReversed = true;

    private boolean upPrev, downPrev, leftPrev, rightPrev, yPrev;

    @Override
    public void runOpMode() {
        rampServoLeft  = hardwareMap.get(Servo.class, "ramp_servo_left");
        rampServoRight = hardwareMap.get(Servo.class, "ramp_servo_right");

        rampServoLeft.setDirection(Servo.Direction.REVERSE);
        rampServoRight.setDirection(Servo.Direction.FORWARD);

        telemetry.addLine("Ramp Servo Tuner Ready (Prop robot up before pressing Play)");
        telemetry.addLine("DPad U/D: +/-0.05 | L/R: +/-0.01 | B: 0.50 | Y: Flip Left Dir");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.dpad_up && !upPrev)       pos = Math.min(1.0, pos + 0.05);
            if (gamepad1.dpad_down && !downPrev)   pos = Math.max(0.0, pos - 0.05);
            if (gamepad1.dpad_right && !rightPrev) pos = Math.min(1.0, pos + 0.01);
            if (gamepad1.dpad_left && !leftPrev)   pos = Math.max(0.0, pos - 0.01);
            if (gamepad1.b)                        pos = 0.50;

            if (gamepad1.y && !yPrev) {
                leftReversed = !leftReversed;
                rampServoLeft.setDirection(leftReversed ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
            }

            upPrev    = gamepad1.dpad_up;
            downPrev  = gamepad1.dpad_down;
            leftPrev  = gamepad1.dpad_left;
            rightPrev = gamepad1.dpad_right;
            yPrev     = gamepad1.y;

            rampServoLeft.setPosition(pos);
            rampServoRight.setPosition(pos);

            telemetry.addData("Current Position", "%.2f", pos);
            telemetry.addData("Left Servo Reversed", leftReversed);
            telemetry.addLine("Note: Write down UP (stowed) and DOWN (deployed) values.");
            telemetry.update();
        }
    }
}
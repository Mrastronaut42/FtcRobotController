package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class TwoWheelOdometry {

    // 8000 PPR / (pi * 32mm) = 79.5775 ticks per mm (use 53.0516 if using 48mm pod wheels)
    public static final double ODO_TICKS_PER_MM = 79.5775;

    // Flip signs (-1 or 1) if an encoder counts negative when pushing forward/left
    private static final int FORWARD_DIR = 1;
    private static final int STRAFE_DIR  = 1;

    // Offsets from robot center of rotation in mm (tune on field during 360-degree spin test)
    private static final double FORWARD_POD_X_OFFSET_MM = -45.0;  // Left/Right offset of forward pod
    private static final double STRAFE_POD_Y_OFFSET_MM  = -120.0; // Front/Back offset of strafe pod

    private final DcMotorEx forwardEncoder;
    private final DcMotorEx strafeEncoder;
    private final IMU imu;

    private int lastForwardTicks = 0;
    private int lastStrafeTicks  = 0;
    private double lastHeadingRad = 0.0;

    private double xMm = 0.0;       // Forward field position (mm)
    private double yMm = 0.0;       // Left/Right field position (mm)
    private double headingRad = 0.0;

    public TwoWheelOdometry(DcMotorEx forwardEncoder, DcMotorEx strafeEncoder, IMU imu) {
        this.forwardEncoder = forwardEncoder;
        this.strafeEncoder  = strafeEncoder;
        this.imu            = imu;
        resetPose(0.0, 0.0, 0.0);
    }

    public void resetPose(double startXMm, double startYMm, double startHeadingDeg) {
        lastForwardTicks = forwardEncoder.getCurrentPosition() * FORWARD_DIR;
        lastStrafeTicks  = strafeEncoder.getCurrentPosition() * STRAFE_DIR;
        imu.resetYaw();
        lastHeadingRad = Math.toRadians(startHeadingDeg);
        xMm = startXMm;
        yMm = startYMm;
        headingRad = lastHeadingRad;
    }

    public void update() {
        int currentForwardTicks = forwardEncoder.getCurrentPosition() * FORWARD_DIR;
        int currentStrafeTicks  = strafeEncoder.getCurrentPosition() * STRAFE_DIR;

        double rawYawRad = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double dTheta = normalizeAngle(rawYawRad - lastHeadingRad);
        lastHeadingRad = rawYawRad;

        double dForwardMm = (currentForwardTicks - lastForwardTicks) / ODO_TICKS_PER_MM;
        double dStrafeMm  = (currentStrafeTicks - lastStrafeTicks) / ODO_TICKS_PER_MM;

        lastForwardTicks = currentForwardTicks;
        lastStrafeTicks  = currentStrafeTicks;

        // Subtract rotational arc induced by pod offset from center
        double robotDx = dForwardMm - (FORWARD_POD_X_OFFSET_MM * dTheta);
        double robotDy = dStrafeMm  - (STRAFE_POD_Y_OFFSET_MM * dTheta);

        // Rotate robot-frame displacement into global field coordinates
        double avgHeading = headingRad + (dTheta / 2.0);
        xMm += robotDx * Math.cos(avgHeading) - robotDy * Math.sin(avgHeading);
        yMm += robotDx * Math.sin(avgHeading) + robotDy * Math.cos(avgHeading);
        headingRad = normalizeAngle(headingRad + dTheta);
    }

    public double getXMm() { return xMm; }
    public double getYMm() { return yMm; }
    public double getHeadingDeg() { return Math.toDegrees(headingRad); }

    private double normalizeAngle(double angle) {
        while (angle > Math.PI)  angle -= 2.0 * Math.PI;
        while (angle < -Math.PI) angle += 2.0 * Math.PI;
        return angle;
    }
}
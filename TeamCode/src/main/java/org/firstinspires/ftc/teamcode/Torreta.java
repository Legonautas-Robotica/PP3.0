package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Torreta {
    private static final double GOL1_X = 57.0;
    private static final double GOL1_Y = 54.5;
    private static final double HD_HEX_20_1_TICKS_PER_REVOLUTION = 537.6;
    private static final double MIN_TURRET_ANGLE_DEGREES = -180.0;
    private static final double MAX_TURRET_ANGLE_DEGREES = 180.0;
    private static final double MOTOR_POWER = 0.5;

    private final double gol1X;
    private final double gol1Y;
    private final double minTurretAngleDegrees;
    private final double maxTurretAngleDegrees;
    private final double ticksPerRevolution;
    private final double motorPower;
    private final DcMotorSimple.Direction motorDirection;

    private DcMotorEx turretMotor;
    private int encoderZero;
    private int targetPosition;
    private double targetAngleDegrees;

    public Torreta(HardwareMap hardwareMap) {
        this(GOL1_X, GOL1_Y, MIN_TURRET_ANGLE_DEGREES, MAX_TURRET_ANGLE_DEGREES,
                HD_HEX_20_1_TICKS_PER_REVOLUTION, MOTOR_POWER,
                DcMotorSimple.Direction.FORWARD);
    }

    public Torreta(double gol1X, double gol1Y,
                   double minTurretAngleDegrees, double maxTurretAngleDegrees,
                   double ticksPerRevolution, double motorPower,
                   DcMotorSimple.Direction motorDirection) {

        this.gol1X = gol1X;
        this.gol1Y = gol1Y;
        this.minTurretAngleDegrees = minTurretAngleDegrees;
        this.maxTurretAngleDegrees = maxTurretAngleDegrees;
        this.ticksPerRevolution = ticksPerRevolution;
        this.motorPower = motorPower;
        this.motorDirection = motorDirection;
    }

    public void init(HardwareMap hardwareMap) {
        turretMotor = hardwareMap.get(DcMotorEx.class, "torreta");
        turretMotor.setDirection(motorDirection);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        encoderZero = turretMotor.getCurrentPosition();
        targetPosition = encoderZero;
        turretMotor.setTargetPosition(targetPosition);
        turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turretMotor.setPower(motorPower);
    }

    public double update(Follower follower) {
        return update(follower.localizer.pose());
    }

    public double update(Pose robotPose) {
        if (turretMotor == null) {
            throw new IllegalStateException("Chame init() antes de atualizar a torreta.");
        }
        if (robotPose == null) {
            throw new IllegalArgumentException("A pose do robo nao pode ser nula.");
        }

        double deltaX = gol1X - robotPose.x();
        double deltaY = gol1Y - robotPose.y();
        if (deltaX == 0.0 && deltaY == 0.0) {
            return targetAngleDegrees;
        }

        double angleToGoal = Math.toDegrees(Math.atan2(deltaY, deltaX));
        double robotHeading = Math.toDegrees(robotPose.heading());
        double relativeAngle = normalizeDegrees(angleToGoal - robotHeading);

        targetAngleDegrees = clamp(relativeAngle, minTurretAngleDegrees, maxTurretAngleDegrees);
        targetPosition = encoderZero
                + (int) Math.round(targetAngleDegrees * ticksPerRevolution / 360.0);
        turretMotor.setTargetPosition(targetPosition);
        turretMotor.setPower(motorPower);
        return targetAngleDegrees;
    }

    public double getTargetAngleDegrees() {
        return targetAngleDegrees;
    }

    public int getTargetPosition() {
        return targetPosition;
    }

    public void stop() {
        if (turretMotor != null) {
            turretMotor.setPower(0.0);
        }
    }

    private static double normalizeDegrees(double angle) {
        return ((angle + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }

    private static double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }
}

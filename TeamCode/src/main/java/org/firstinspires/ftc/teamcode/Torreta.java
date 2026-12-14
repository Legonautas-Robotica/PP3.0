package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Torreta {
    private static final double ARENA_SIZE = 141.5;
    private static final double TARGET_SWITCH_Y = 70.0;
    private static final double GOL1_X = 57.0;
    private static final double GOL1_Y = 54.5;
    private static final double GOL2_X = 57.0;
    private static final double GOL2_Y = 87.0;
    private static final double HD_HEX_20_1_TICKS_PER_REVOLUTION = 537.6;
    private static final double MIN_TURRET_ANGLE_DEGREES = -180.0;
    private static final double MAX_TURRET_ANGLE_DEGREES = 180.0;
    private static final double MOTOR_POWER = 0.5;

    private final double gol1X;
    private final double gol1Y;
    private final double gol2X;
    private final double gol2Y;
    private final double targetSwitchY;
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
        this(GOL1_X, GOL1_Y, GOL2_X, GOL2_Y, TARGET_SWITCH_Y,
                MIN_TURRET_ANGLE_DEGREES, MAX_TURRET_ANGLE_DEGREES,
                HD_HEX_20_1_TICKS_PER_REVOLUTION, MOTOR_POWER,
                DcMotorSimple.Direction.FORWARD);
    }

    public Torreta(double gol1X, double gol1Y, double gol2X, double gol2Y, double targetSwitchY,
                   double minTurretAngleDegrees, double maxTurretAngleDegrees,
                   double ticksPerRevolution, double motorPower,
                   DcMotorSimple.Direction motorDirection) {

        this.gol1X = gol1X;
        this.gol1Y = gol1Y;
        this.gol2X = gol2X;
        this.gol2Y = gol2Y;
        this.targetSwitchY = targetSwitchY;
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

        double targetX;
        double targetY;
        if (robotPose.y() >= targetSwitchY) {
            targetX = gol1X;
            targetY = gol1Y;
        } else {
            targetX = gol2X;
            targetY = gol2Y;
        }

        double deltaX = targetX - robotPose.x();
        double deltaY = targetY - robotPose.y();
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

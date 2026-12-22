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
    private static final double GOL2_X = 57.0;
    private static final double GOL2_Y = 87.0;
    private static final double GOAL_SELECTION_Y = 70.0;
    private static final double HD_HEX_5_1_TICKS_PER_REVOLUTION = 146.44;
    private static final double MIN_TURRET_ANGLE_DEGREES = -180.0;
    private static final double MAX_TURRET_ANGLE_DEGREES = 180.0;
    private static final double MOTOR_POWER = 0.5;

    private final double gol1X;
    private final double gol1Y;
    private final double gol2X;
    private final double gol2Y;
    private final double minTurretAngleDegrees;
    private final double maxTurretAngleDegrees;
    private final double ticksPerRevolution;
    private final double motorPower;
    private final DcMotorSimple.Direction motorDirection;

    private DcMotorEx turretMotor;
    private int encoderZero;
    private int targetPosition;
    private double targetAngleDegrees;
    private boolean targetingGoal1 = true;

    public Torreta(HardwareMap hardwareMap) {
        this(hardwareMap, GOL1_X, GOL1_Y, GOL2_X, GOL2_Y);
    }

    public Torreta(HardwareMap hardwareMap, double gol1X, double gol1Y,
                   double gol2X, double gol2Y) {
        this(gol1X, gol1Y, gol2X, gol2Y,
                MIN_TURRET_ANGLE_DEGREES, MAX_TURRET_ANGLE_DEGREES,
                HD_HEX_5_1_TICKS_PER_REVOLUTION, MOTOR_POWER,
                DcMotorSimple.Direction.FORWARD);
    }

    public Torreta(double gol1X, double gol1Y,
                   double minTurretAngleDegrees, double maxTurretAngleDegrees,
                   double ticksPerRevolution, double motorPower,
                   DcMotorSimple.Direction motorDirection) {
        this(gol1X, gol1Y, GOL2_X, GOL2_Y, minTurretAngleDegrees,
                maxTurretAngleDegrees, ticksPerRevolution, motorPower,
                motorDirection);
    }

    private Torreta(double gol1X, double gol1Y, double gol2X, double gol2Y,
                    double minTurretAngleDegrees, double maxTurretAngleDegrees,
                    double ticksPerRevolution, double motorPower,
                    DcMotorSimple.Direction motorDirection) {
        this.gol1X = gol1X;
        this.gol1Y = gol1Y;
        this.gol2X = gol2X;
        this.gol2Y = gol2Y;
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
        if (follower == null) {
            throw new IllegalArgumentException("O follower nao pode ser nulo.");
        }
        return update(follower.localizer.pose());
    }

    public double update(Pose robotPose) {
        if (turretMotor == null) {
            throw new IllegalStateException("Chame init() antes de atualizar a torreta.");
        }
        if (robotPose == null) {
            throw new IllegalArgumentException("A pose do robo nao pode ser nula.");
        }

        if (robotPose.y() >= GOAL_SELECTION_Y) {
            targetingGoal1 = true;
        } else {
            targetingGoal1 = false;
        }

        double targetX = targetingGoal1 ? gol1X : gol2X;
        double targetY = targetingGoal1 ? gol1Y : gol2Y;
        double deltaX = targetX - robotPose.x();
        double deltaY = targetY - robotPose.y();
        if (deltaX == 0.0 && deltaY == 0.0) {
            return targetAngleDegrees;
        }

        double angleToGoal = Math.toDegrees(Math.atan2(deltaY, deltaX));
        double robotHeading = Math.toDegrees(robotPose.heading());
        double relativeAngle = normalizeDegrees(angleToGoal - robotHeading);

        targetAngleDegrees = clamp(relativeAngle, minTurretAngleDegrees, maxTurretAngleDegrees);
        int newTargetPosition = encoderZero
                + (int) Math.round(targetAngleDegrees * ticksPerRevolution / 360.0);
        if (newTargetPosition != targetPosition) {
            targetPosition = newTargetPosition;
            turretMotor.setTargetPosition(targetPosition);
        }
        return targetAngleDegrees;
    }

    public double getTargetAngleDegrees() {
        return targetAngleDegrees;
    }

    public int getTargetPosition() {
        return targetPosition;
    }

    public String getTargetGoal() {
        return targetingGoal1 ? "Goal 1" : "Goal 2";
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

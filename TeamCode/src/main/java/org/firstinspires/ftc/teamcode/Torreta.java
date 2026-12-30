package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Torreta {
    private static final double GOAL_SELECTION_Y = 70.0;
    private static final double GOAL_SELECTION_HYSTERESIS = 1.0;
    private static final double MIN_TURRET_ANGLE_DEGREES = -260.0;
    private static final double MAX_TURRET_ANGLE_DEGREES = 80.0;
    private static final double HD_HEX_TICKS_PER_MOTOR_REVOLUTION = 28.0;
    private static final double MOTOR_TO_TURRET_GEAR_RATIO = 15.0;
    private static final double TURRET_TICKS_PER_REVOLUTION =
            HD_HEX_TICKS_PER_MOTOR_REVOLUTION * MOTOR_TO_TURRET_GEAR_RATIO;
    private static final double MAX_TARGET_SLEW_DEGREES_PER_SECOND = 270.0;
    private static final double KP = 0.015;
    private static final double KI = 0.02;
    private static final double KD = 0.00075;
    private static final double KF = 0.05;
    private static final double KV = 0.0;
    private static final double CONTROL_TOLERANCE_DEGREES = 1.0;
    private static final double I_ZONE_DEGREES = 8.0;
    private static final double MAX_POWER = 0.5;

    private final double gol1X;
    private final double gol1Y;
    private final double gol2X;
    private final double gol2Y;

    private DcMotorEx turretMotor;
    private int targetPosition;
    private double requestedAngleDegrees;
    private double commandedAngleDegrees;
    private boolean targetingGoal1;
    private boolean goalSelectionInitialized;
    private boolean targetReachable = true;
    private long previousUpdateNanos;
    private double previousErrorDegrees;
    private double integral;

    public Torreta(double gol1X, double gol1Y, double gol2X, double gol2Y) {
        requireFinite(gol1X, "gol1 X");
        requireFinite(gol1Y, "gol1 Y");
        requireFinite(gol2X, "gol2 X");
        requireFinite(gol2Y, "gol2 Y");
        this.gol1X = gol1X;
        this.gol1Y = gol1Y;
        this.gol2X = gol2X;
        this.gol2Y = gol2Y;
    }

    public void init(HardwareMap hardwareMap) {
        turretMotor = hardwareMap.get(DcMotorEx.class, "torreta");
        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setPower(0.0);

        targetPosition = 0;
        commandedAngleDegrees = 0.0;
        previousUpdateNanos = 0L;
        previousErrorDegrees = 0.0;
        integral = 0.0;
    }

    public double update(Follower follower) {
        if (follower == null) {
            throw new IllegalArgumentException("O follower nao pode ser nulo.");
        }
        return update(follower.pose());
    }

    public double update(Pose robotPose) {
        if (turretMotor == null) {
            throw new IllegalStateException("Chame init() antes de atualizar a torreta.");
        }
        if (robotPose == null
                || !Double.isFinite(robotPose.x())
                || !Double.isFinite(robotPose.y())
                || !Double.isFinite(robotPose.heading())) {
            targetReachable = false;
            holdCurrentPosition();
            return requestedAngleDegrees;
        }

        selectGoal(robotPose.y());
        double targetX = targetingGoal1 ? gol1X : gol2X;
        double targetY = targetingGoal1 ? gol1Y : gol2Y;
        double deltaX = targetX - robotPose.x();
        double deltaY = targetY - robotPose.y();
        if (deltaX == 0.0 && deltaY == 0.0) {
            targetReachable = false;
            holdCurrentPosition();
            return requestedAngleDegrees;
        }

        double targetGlobalAngle = Math.toDegrees(Math.atan2(deltaY, deltaX));
        double robotHeading = Math.toDegrees(robotPose.heading());
        requestedAngleDegrees = normalizeDegrees(targetGlobalAngle - robotHeading);

        double currentAngleDegrees = getCurrentAngleDegrees();
        double reachableAngle = closestReachableEquivalent(requestedAngleDegrees, currentAngleDegrees);
        if (Double.isNaN(reachableAngle)) {
            targetReachable = false;
            holdCurrentPosition();
            return requestedAngleDegrees;
        }

        targetReachable = true;
        double deltaTime = getDeltaTimeSeconds();
        double maxStep = MAX_TARGET_SLEW_DEGREES_PER_SECOND * deltaTime;
        double previousCommandedAngleDegrees = commandedAngleDegrees;
        commandedAngleDegrees += clamp(reachableAngle - commandedAngleDegrees, -maxStep, maxStep);
        commandedAngleDegrees = clamp(
                commandedAngleDegrees,
                MIN_TURRET_ANGLE_DEGREES,
                MAX_TURRET_ANGLE_DEGREES
        );

        double commandedVelocity = (commandedAngleDegrees - previousCommandedAngleDegrees)
                / Math.max(deltaTime, 0.001);
        updatePidf(commandedAngleDegrees, commandedVelocity, deltaTime);
        targetPosition = ticksForAngle(commandedAngleDegrees);
        return requestedAngleDegrees;
    }

    public double getTargetAngleDegrees() {
        return requestedAngleDegrees;
    }

    public double getCommandedAngleDegrees() {
        return commandedAngleDegrees;
    }

    public int getTargetPosition() {
        return targetPosition;
    }

    public double getCurrentAngleDegrees() {
        if (turretMotor == null) {
            throw new IllegalStateException("Chame init() antes de ler o angulo da torreta.");
        }
        return -(turretMotor.getCurrentPosition() * 360.0 / TURRET_TICKS_PER_REVOLUTION);
    }

    public int getCurrentEncoderPosition() {
        if (turretMotor == null) {
            throw new IllegalStateException("Chame init() antes de ler o encoder da torreta.");
        }
        return turretMotor.getCurrentPosition();
    }

    public boolean isTargetReachable() {
        return targetReachable;
    }

    public String getTargetGoal() {
        if (!goalSelectionInitialized) {
            return "Aguardando pose";
        }
        return targetingGoal1 ? "Goal 1" : "Goal 2";
    }

    public void stop() {
        if (turretMotor != null) {
            turretMotor.setPower(0.0);
        }
    }

    private void selectGoal(double robotY) {
        if (!goalSelectionInitialized) {
            targetingGoal1 = robotY <= GOAL_SELECTION_Y;
            goalSelectionInitialized = true;
        } else if (targetingGoal1
                && robotY > GOAL_SELECTION_Y + GOAL_SELECTION_HYSTERESIS) {
            targetingGoal1 = false;
        } else if (!targetingGoal1
                && robotY < GOAL_SELECTION_Y - GOAL_SELECTION_HYSTERESIS) {
            targetingGoal1 = true;
        }
    }

    private double closestReachableEquivalent(double angleDegrees, double currentAngleDegrees) {
        double closestAngle = Double.NaN;
        double smallestTravel = Double.POSITIVE_INFINITY;
        for (int revolution = -1; revolution <= 1; revolution++) {
            double candidate = angleDegrees + revolution * 360.0;
            if (candidate < MIN_TURRET_ANGLE_DEGREES || candidate > MAX_TURRET_ANGLE_DEGREES) {
                continue;
            }

            double travel = Math.abs(candidate - currentAngleDegrees);
            if (travel < smallestTravel) {
                closestAngle = candidate;
                smallestTravel = travel;
            }
        }
        return closestAngle;
    }

    private void holdCurrentPosition() {
        double currentAngle = getCurrentAngleDegrees();
        double safeAngle = clamp(
                currentAngle,
                MIN_TURRET_ANGLE_DEGREES,
                MAX_TURRET_ANGLE_DEGREES
        );
        int safePosition = ticksForAngle(safeAngle);
        if (safePosition != targetPosition) {
            targetPosition = safePosition;
            commandedAngleDegrees = safeAngle;
        }
        updatePidf(safeAngle, 0.0, 0.02);
    }

    private void updatePidf(double targetAngleDegrees, double targetVelocityDegreesPerSecond,
                            double deltaTime) {
        double error = targetAngleDegrees - getCurrentAngleDegrees();
        double derivative = (error - previousErrorDegrees) / Math.max(deltaTime, 0.001);
        previousErrorDegrees = error;

        if (Math.abs(error) < I_ZONE_DEGREES) {
            integral += error * deltaTime;
        } else {
            integral = 0.0;
        }

        double feedforward = Math.abs(error) > CONTROL_TOLERANCE_DEGREES
                ? KF * Math.signum(error)
                : 0.0;
        double output = clamp(
                KP * error
                        + KI * integral
                        + KD * derivative
                        + feedforward
                        + KV * targetVelocityDegreesPerSecond,
                -MAX_POWER,
                MAX_POWER
        );
        turretMotor.setPower(-output);
    }

    private int ticksForAngle(double angleDegrees) {
        return (int) Math.round(-angleDegrees * TURRET_TICKS_PER_REVOLUTION / 360.0);
    }

    private double getDeltaTimeSeconds() {
        long now = System.nanoTime();
        double deltaTime = previousUpdateNanos == 0L
                ? 0.02
                : (now - previousUpdateNanos) / 1_000_000_000.0;
        previousUpdateNanos = now;
        return clamp(deltaTime, 0.001, 0.05);
    }

    private static double normalizeDegrees(double angle) {
        return ((angle + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }

    private static double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }

    private static void requireFinite(double value, String name) {
        if (!Double.isFinite(value)) {
            throw new IllegalArgumentException(name + " deve ser um valor finito.");
        }
    }
}

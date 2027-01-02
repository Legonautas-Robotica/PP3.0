package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class TorretaSimples {
    private static final double GOAL_SELECTION_Y = 70.0;
    private static final double HD_HEX_TICKS_PER_REVOLUTION = 28.0;
    private static final double MOTOR_TO_TURRET_GEAR_RATIO = 15.0;
    private static final double TURRET_TICKS_PER_REVOLUTION =
            HD_HEX_TICKS_PER_REVOLUTION * MOTOR_TO_TURRET_GEAR_RATIO;
    private static final double MIN_ANGLE_DEGREES = -90.0;
    private static final double MAX_ANGLE_DEGREES = 270.0;
    private static final double KP = 0.015;
    private static final double KI = 0.02;
    private static final double KD = 0.00075;
    private static final double MAX_POWER = 0.5;
    private static final double MAX_INTEGRAL = MAX_POWER / KI;

    private final double gol1X;
    private final double gol1Y;
    private final double gol2X;
    private final double gol2Y;

    private DcMotorEx motor;
    private boolean targetingGoal1;
    private boolean goalSelectionInitialized;
    private boolean targetReachable;
    private double targetAngleDegrees;
    private double integral;
    private double previousError;
    private long previousUpdateNanos;

    public TorretaSimples(double gol1X, double gol1Y, double gol2X, double gol2Y) {
        this.gol1X = gol1X;
        this.gol1Y = gol1Y;
        this.gol2X = gol2X;
        this.gol2Y = gol2Y;
    }

    public void init(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "torreta");
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.0);
        integral = 0.0;
        previousError = 0.0;
        previousUpdateNanos = 0L;
    }

    public void update(Follower follower) {
        if (follower == null) {
            throw new IllegalArgumentException("O follower nao pode ser nulo.");
        }
        update(follower.pose());
    }

    public void update(Pose robotPose) {
        requireInitialized();
        if (robotPose == null
                || !Double.isFinite(robotPose.x())
                || !Double.isFinite(robotPose.y())
                || !Double.isFinite(robotPose.heading())) {
            targetReachable = false;
            motor.setPower(0.0);
            integral = 0.0;
            previousUpdateNanos = 0L;
            return;
        }

        selectGoal(robotPose.y());
        double goalX = targetingGoal1 ? gol1X : gol2X;
        double goalY = targetingGoal1 ? gol1Y : gol2Y;
        double deltaX = goalX - robotPose.x();
        double deltaY = goalY - robotPose.y();
        if (deltaX == 0.0 && deltaY == 0.0) {
            targetReachable = false;
            motor.setPower(0.0);
            return;
        }

        double relativeAngle = normalizeDegrees(
                Math.toDegrees(Math.atan2(deltaY, deltaX))
                        - Math.toDegrees(robotPose.heading())
        );
        // Encoder zero is the turret facing the robot's right side (-90 degrees).
        double requestedAngle = relativeAngle + 90.0;
        double currentAngleDegrees = getCurrentAngleDegrees();
        double reachableAngle = closestReachableEquivalent(requestedAngle, currentAngleDegrees);
        if (Double.isNaN(reachableAngle)) {
            targetReachable = false;
            motor.setPower(0.0);
            return;
        }
        targetAngleDegrees = reachableAngle;
        targetReachable = true;

        double error = targetAngleDegrees - currentAngleDegrees;
        long now = System.nanoTime();
        double deltaTime = previousUpdateNanos == 0L
                ? 0.02
                : Math.max((now - previousUpdateNanos) / 1_000_000_000.0, 0.001);
        double derivative = previousUpdateNanos == 0L
                ? 0.0
                : (error - previousError) / deltaTime;
        previousUpdateNanos = now;
        previousError = error;
        integral = clamp(integral + error * deltaTime, -MAX_INTEGRAL, MAX_INTEGRAL);

        double output = clamp(
                KP * error + KI * integral + KD * derivative,
                -MAX_POWER,
                MAX_POWER
        );
        motor.setPower(-output);
    }

    public double getTargetAngleDegrees() {
        return targetAngleDegrees;
    }

    public double getCommandedAngleDegrees() {
        return targetAngleDegrees;
    }

    public double getCurrentAngleDegrees() {
        requireInitialized();
        return -motor.getCurrentPosition() * 360.0 / TURRET_TICKS_PER_REVOLUTION;
    }

    public double getErrorDegrees() {
        return targetAngleDegrees - getCurrentAngleDegrees();
    }

    public int getCurrentEncoderPosition() {
        requireInitialized();
        return motor.getCurrentPosition();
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
        if (motor != null) {
            motor.setPower(0.0);
        }
    }

    private void selectGoal(double robotY) {
        if (!goalSelectionInitialized) {
            targetingGoal1 = robotY <= GOAL_SELECTION_Y;
            goalSelectionInitialized = true;
        } else if (targetingGoal1 && robotY > GOAL_SELECTION_Y + 1.0) {
            targetingGoal1 = false;
        } else if (!targetingGoal1 && robotY < GOAL_SELECTION_Y - 1.0) {
            targetingGoal1 = true;
        }
    }

    private void requireInitialized() {
        if (motor == null) {
            throw new IllegalStateException("Chame init() antes de atualizar a torreta.");
        }
    }

    private double closestReachableEquivalent(double angleDegrees, double currentAngleDegrees) {
        double closestAngle = Double.NaN;
        double smallestTravel = Double.POSITIVE_INFINITY;
        for (int revolution = -1; revolution <= 1; revolution++) {
            double candidate = angleDegrees + revolution * 360.0;
            if (candidate < MIN_ANGLE_DEGREES || candidate > MAX_ANGLE_DEGREES) {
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

    private static double normalizeDegrees(double angle) {
        double normalized = ((angle % 360.0) + 360.0) % 360.0;
        return normalized > 180.0 ? normalized - 360.0 : normalized;
    }

    private static double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }
}

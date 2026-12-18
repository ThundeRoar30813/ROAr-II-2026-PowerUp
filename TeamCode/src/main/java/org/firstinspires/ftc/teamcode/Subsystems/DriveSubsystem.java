package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
public class DriveSubsystem {

    // Parametros ajustables en FTC Dashboard para Shoot-on-the-Move
    public static double BALL_HORIZONTAL_SPEED_IN_S = 185.0; // Velocidad horizontal promedio de pelota
    public static double SHOOT_ON_MOVE_LEAD_GAIN = 1.0;      // Multiplicador de adelanto (0.8 - 1.2)
    public static double VELOCITY_FILTER_ALPHA = 0.35;       // Suavizado de velocidad (0.2 - 0.5)

    // =========================================
    // FOLLOWER
    // =========================================

    private final Follower follower;

    private double lastX = Double.NaN;
    private double lastY = Double.NaN;
    private long lastVelNs = 0;
    private double fieldVx = 0.0;
    private double fieldVy = 0.0;

    // =========================================
    // CONSTRUCTOR NORMAL - TELEOP
    // =========================================

    public DriveSubsystem(HardwareMap hardwareMap) {
        follower = Constants.create(hardwareMap);
    }

    // =========================================
    // CONSTRUCTOR COMPARTIDO - AUTONOMO IVY
    // =========================================

    public DriveSubsystem(Follower follower) {
        if (follower == null) {
            throw new IllegalArgumentException(
                    "El Follower no puede ser null"
            );
        }
        this.follower = follower;
    }

    // =========================================
    // UPDATE
    // =========================================

    public void update() {
        follower.update();

        long now = System.nanoTime();
        double x = follower.pose().x();
        double y = follower.pose().y();

        if (Double.isFinite(x) && Double.isFinite(y)) {
            if (Double.isFinite(lastX) && Double.isFinite(lastY) && lastVelNs > 0) {
                double dt = (now - lastVelNs) * 1e-9;
                if (dt >= 0.002 && dt <= 0.15) {
                    double rawVx = Range.clip((x - lastX) / dt, -100.0, 100.0);
                    double rawVy = Range.clip((y - lastY) / dt, -100.0, 100.0);
                    fieldVx = (1.0 - VELOCITY_FILTER_ALPHA) * fieldVx + VELOCITY_FILTER_ALPHA * rawVx;
                    fieldVy = (1.0 - VELOCITY_FILTER_ALPHA) * fieldVy + VELOCITY_FILTER_ALPHA * rawVy;
                }
            }
            lastX = x;
            lastY = y;
            lastVelNs = now;
        }
    }

    // =========================================
    // MANUAL DRIVE
    // =========================================

    public void drive(
            double forward,
            double strafe,
            double turn) {

        follower.manual(
                forward,
                strafe,
                turn
        );
    }

    // =========================================
    // STOP
    // =========================================

    public void stop() {
        follower.manual(0, 0, 0);
    }

    // =========================================
    // SET INITIAL POSE
    // =========================================

    public void setInitialPose(
            double x,
            double y,
            double headingDegrees) {

        follower.setPose(
                new Pose(
                        x,
                        y,
                        Math.toRadians(headingDegrees)
                )
        );
        lastX = x;
        lastY = y;
        lastVelNs = System.nanoTime();
        fieldVx = 0.0;
        fieldVy = 0.0;
    }

    // =========================================
    // SET POSE
    // =========================================

    public void setPose(Pose pose) {
        follower.setPose(pose);
        if (pose != null) {
            lastX = pose.x();
            lastY = pose.y();
            lastVelNs = System.nanoTime();
            fieldVx = 0.0;
            fieldVy = 0.0;
        }
    }

    // =========================================
    // GET POSE
    // =========================================

    public Pose getPose() {
        return follower.pose();
    }

    // =========================================
    // POSITION
    // =========================================

    public double getX() {
        return follower.pose().x();
    }

    public double getY() {
        return follower.pose().y();
    }

    // =========================================
    // VELOCIDADES EN CAMPO (IN/S) Y PROYECCION DE DISPARO
    // =========================================

    public double getFieldVelocityX() {
        return fieldVx;
    }

    public double getFieldVelocityY() {
        return fieldVy;
    }

    public double getLinearSpeed() {
        return Math.hypot(fieldVx, fieldVy);
    }

    public double estimateFlightTimeSeconds(double targetX, double targetY) {
        double dist = Math.hypot(targetX - getX(), targetY - getY());
        double speed = Math.max(60.0, BALL_HORIZONTAL_SPEED_IN_S);
        return Range.clip(dist / speed, 0.20, 0.90);
    }

    /**
     * Devuelve {effectiveX, effectiveY} para consultar ShooterTableAzul/Rojo en movimiento.
     */
    public double[] getVirtualRobotCoordsForShot(double goalX, double goalY) {
        double tFlight = estimateFlightTimeSeconds(goalX, goalY);
        double effX = getX() + (fieldVx * tFlight * SHOOT_ON_MOVE_LEAD_GAIN);
        double effY = getY() + (fieldVy * tFlight * SHOOT_ON_MOVE_LEAD_GAIN);
        return new double[]{effX, effY};
    }

    // =========================================
    // HEADING
    // =========================================

    public double getHeadingDegrees() {
        return Math.toDegrees(
                follower.pose().heading()
        );
    }

    public double getHeadingRadians() {
        return follower.pose().heading();
    }

    // =========================================
    // GET FOLLOWER
    // =========================================

    public Follower getFollower() {
        return follower;
    }
}
package org.firstinspires.ftc.teamcode.Commands.turret;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.TurretSubsystemV4;

@Config
public class TurretAimClusterController {

    public enum Mode {
        COMBINED,
        PEDRO_ONLY,
        VISION_ONLY
    }

    // 100% Odometria Pedro Pathing en todos los clusters
    public static Mode DEFAULT_MODE = Mode.PEDRO_ONLY;

    // Offsets finos fijos por cada uno de los 4 Clusters (editables en Dashboard)
    public static double RED_TOP_OFFSET_DEG = 0.0;
    public static double RED_BOTTOM_OFFSET_DEG = 0.0;
    public static double BLUE_TOP_OFFSET_DEG = 0.0;
    public static double BLUE_BOTTOM_OFFSET_DEG = 0.0;

    // Offset temporal por paso en Autonomo (no pisa los de Dashboard)
    public static double EXTRA_ROUTINE_OFFSET_DEG = 0.0;

    // Signos de cinematica
    public static double TURRET_DIRECTION_SIGN = -1.0;
    public static double TX_SIGN = 1.0;
    public static double CLUSTER_GEOMETRY_SIGN = -1.0;

    public static double SINGLE_TAG_OFFSET_SCALE = 0.85;
    public static double TURRET_FIELD_ZERO_DEG = 0.0;

    // Shoot-on-the-Move
    public static boolean SHOOT_ON_MOVE_ENABLED = true;
    public static double MOVING_VISION_FREEZE_SPEED_IN_S = 20.0;

    public static double TX_DEADBAND = 2.0;
    public static double MAX_VISION_OFFSET = 0.0;
    public static double MAX_COHERENT_VISION_ERR_DEG = 8.0;
    public static double VISION_SAMPLE_INTERVAL_S = 0.04;

    public static double KALMAN_Q = 0.03;
    public static double KALMAN_R = 18.0;

    // Margen de seguridad antes del limite fisico de cables para nunca activar fault
    public static double CABLE_SOFT_MARGIN_DEG = 3.5;

    public static double MAX_TARGET_RATE_DEG_S = 620.0;
    public static double VISION_ONLY_KP = 0.60;
    public static double MAX_VISION_AGE_MS = 120.0;

    private final DriveSubsystem drive;
    private final TurretSubsystemV4 turret;
    private final TurretVisionSwyft vision;

    private Mode mode = Mode.PEDRO_ONLY;
    private boolean enabled = false;
    private String status = "DISABLED";

    private AprilTagCluster.ClusterType lastClusterType = null;
    private double baseTarget = 0.0;
    private double visionOffset = 0.0;
    private double lastRawClusterTxError = 0.0;

    private double lastCommandTarget = Double.NaN;
    private double lastHeading = Double.NaN;
    private double filteredHeadingVelocity = 0.0;
    private long lastUpdateNs = 0;

    private boolean validPedroTarget = false;
    private boolean validVisionTarget = false;

    public TurretAimClusterController(
            DriveSubsystem drive,
            TurretSubsystemV4 turret,
            TurretVisionSwyft vision) {
        this.drive = drive;
        this.turret = turret;
        this.vision = vision;
    }

    private double getClusterOffset(AprilTagCluster.ClusterType type) {
        switch (type) {
            case RED_SCORING_TOP: return RED_TOP_OFFSET_DEG;
            case RED_AUDIENCE_BOTTOM: return RED_BOTTOM_OFFSET_DEG;
            case BLUE_SCORING_TOP: return BLUE_TOP_OFFSET_DEG;
            case BLUE_AUDIENCE_BOTTOM:
            default: return BLUE_BOTTOM_OFFSET_DEG;
        }
    }

    public void setMode(Mode newMode) {
        this.mode = Mode.PEDRO_ONLY;
    }

    public Mode getMode() {
        return Mode.PEDRO_ONLY;
    }

    public void enable() {
        if (turret.isFault()) {
            turret.clearFault();
        }
        turret.enableHold();
        if (!turret.isEnabled()) {
            enabled = false;
            status = "TURRET_NOT_ENABLED";
            return;
        }
        enabled = true;
        resetTracking();
    }

    public void resetVisionLock() {
        visionOffset = 0.0;
        lastRawClusterTxError = 0.0;
    }

    private void resetTracking() {
        baseTarget = turret.getAngle();
        resetVisionLock();
        lastClusterType = vision.getCluster().getType();
        lastHeading = Double.NaN;
        filteredHeadingVelocity = 0.0;
        lastCommandTarget = turret.getAngle();
        lastUpdateNs = System.nanoTime();
        validPedroTarget = false;
        validVisionTarget = false;
        status = "PEDRO_READY";
    }

    public void disable() {
        enabled = false;
        turret.setVelocityFeedforward(0);
        turret.disable();
        status = "DISABLED";
    }

    private double wrap180(double angle) {
        angle %= 360.0;
        if (angle > 180.0) angle -= 360.0;
        if (angle < -180.0) angle += 360.0;
        return angle;
    }

    private double safeEquivalent(double desired, double current) {
        double softMin = TurretSubsystemV4.MIN_ANGLE_DEG + CABLE_SOFT_MARGIN_DEG;
        double softMax = TurretSubsystemV4.MAX_ANGLE_DEG - CABLE_SOFT_MARGIN_DEG;

        double best = Double.NaN;
        double bestDistance = Double.POSITIVE_INFINITY;

        for (int k = -2; k <= 2; k++) {
            double candidate = desired + 360.0 * k;
            if (candidate >= softMin && candidate <= softMax) {
                double distance = Math.abs(candidate - current);
                if (distance < bestDistance) {
                    bestDistance = distance;
                    best = candidate;
                }
            }
        }

        if (Double.isFinite(best)) {
            return best;
        }

        double norm360 = ((desired % 360.0) + 360.0) % 360.0;
        double distToMax = Math.abs(wrap180(norm360 - softMax));
        double distToMin = Math.abs(wrap180(norm360 - softMin));

        return (distToMax <= distToMin) ? softMax : softMin;
    }

    public void update() {
        if (!enabled) return;

        if (turret.isFault()) {
            turret.clearFault();
            turret.enableHold();
        }
        if (!turret.isEnabled()) {
            turret.enableHold();
        }

        long now = System.nanoTime();
        double dt = (now - lastUpdateNs) * 1e-9;
        lastUpdateNs = now;

        if (!Double.isFinite(dt) || dt < 0.001 || dt > 0.15) {
            dt = 0.02;
        }

        AprilTagCluster cluster = vision.getCluster();
        if (cluster.getType() != lastClusterType) {
            lastClusterType = cluster.getType();
        }

        validVisionTarget = false;
        visionOffset = 0.0;

        double robotX = drive.getX();
        double robotY = drive.getY();
        double heading = drive.getHeadingDegrees();
        double currentAngle = turret.getAngle();

        double vx = drive.getFieldVelocityX();
        double vy = drive.getFieldVelocityY();
        double linearSpeed = Math.hypot(vx, vy);
        boolean isMovingFast = SHOOT_ON_MOVE_ENABLED && (linearSpeed > MOVING_VISION_FREEZE_SPEED_IN_S);

        double[] centerCoords = cluster.getClusterCenter();
        double clusterOffsetDeg = getClusterOffset(cluster.getType()) + EXTRA_ROUTINE_OFFSET_DEG;

        validPedroTarget = false;
        double pedroClusterTarget = currentAngle;
        double velocityFF = 0.0;

        if (centerCoords != null
                && Double.isFinite(robotX)
                && Double.isFinite(robotY)
                && Double.isFinite(heading)) {

            double goalX = centerCoords[0];
            double goalY = centerCoords[1];

            if (SHOOT_ON_MOVE_ENABLED && linearSpeed > 4.0) {
                double tFlight = drive.estimateFlightTimeSeconds(goalX, goalY);
                goalX -= vx * tFlight * DriveSubsystem.SHOOT_ON_MOVE_LEAD_GAIN;
                goalY -= vy * tFlight * DriveSubsystem.SHOOT_ON_MOVE_LEAD_GAIN;
            }

            double dxCenter = goalX - robotX;
            double dyCenter = goalY - robotY;
            double distSq = dxCenter * dxCenter + dyCenter * dyCenter;

            if (distSq > 0.01) {
                validPedroTarget = true;
                double fieldAngleAim = Math.toDegrees(Math.atan2(dyCenter, dxCenter));

                pedroClusterTarget = TURRET_DIRECTION_SIGN *
                        (fieldAngleAim - heading - TURRET_FIELD_ZERO_DEG)
                        + clusterOffsetDeg;

                if (Double.isFinite(lastHeading)) {
                    double headingDelta = wrap180(heading - lastHeading);
                    double headingVelocity = Range.clip(headingDelta / dt, -500, 500);
                    filteredHeadingVelocity = 0.65 * filteredHeadingVelocity + 0.35 * headingVelocity;
                }

                lastHeading = heading;

                double translationalAngularVelDegS = Math.toDegrees((dxCenter * (-vy) - dyCenter * (-vx)) / distSq);
                translationalAngularVelDegS = Range.clip(translationalAngularVelDegS, -250.0, 250.0);

                velocityFF = TURRET_DIRECTION_SIGN * (translationalAngularVelDegS - filteredHeadingVelocity);
            }
        }

        if (!validPedroTarget) {
            status = "NO_PEDRO_TARGET";
            holdTarget();
            return;
        }

        status = isMovingFast ? "PEDRO_MOVING_LEAD" : "PEDRO_ONLY_LOCK";
        double desired = pedroClusterTarget;

        double safe = safeEquivalent(desired, currentAngle);
        if (!Double.isFinite(lastCommandTarget)) {
            lastCommandTarget = currentAngle;
        }

        if (Math.abs(safe - lastCommandTarget) > 140.0) {
            lastCommandTarget = safe;
            status = "UNWINDING_TURRET";
        } else {
            double maxStep = MAX_TARGET_RATE_DEG_S * dt;
            lastCommandTarget += Range.clip(safe - lastCommandTarget, -maxStep, maxStep);
        }

        double softMin = TurretSubsystemV4.MIN_ANGLE_DEG + CABLE_SOFT_MARGIN_DEG;
        double softMax = TurretSubsystemV4.MAX_ANGLE_DEG - CABLE_SOFT_MARGIN_DEG;
        lastCommandTarget = Range.clip(lastCommandTarget, softMin, softMax);

        baseTarget = lastCommandTarget;

        if (turret.isAtLimit() && Math.abs(safe - currentAngle) < 5.0) {
            velocityFF = 0.0;
        }

        turret.setVelocityFeedforward(velocityFF);
        turret.setTarget(baseTarget);
        turret.update();
    }

    private void holdTarget() {
        turret.setVelocityFeedforward(0);
        double target = turret.getTarget();
        if (!Double.isFinite(target)) target = turret.getAngle();

        double softMin = TurretSubsystemV4.MIN_ANGLE_DEG + CABLE_SOFT_MARGIN_DEG;
        double softMax = TurretSubsystemV4.MAX_ANGLE_DEG - CABLE_SOFT_MARGIN_DEG;
        target = Range.clip(target, softMin, softMax);
        baseTarget = target;
        lastCommandTarget = target;

        turret.setTarget(target);
        turret.update();
    }

    public boolean isEnabled() { return enabled; }
    public String getStatus() { return status; }
    public double getBaseTarget() { return baseTarget; }
    public double getVisionOffset() { return 0.0; }
    public double getFilteredTxError() { return 0.0; }
    public boolean hasValidPedroTarget() { return validPedroTarget; }
    public boolean hasValidVisionTarget() { return false; }
}
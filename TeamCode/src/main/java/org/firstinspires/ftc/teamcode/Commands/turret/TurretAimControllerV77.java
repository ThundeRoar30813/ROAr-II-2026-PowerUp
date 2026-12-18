package org.firstinspires.ftc.teamcode.Commands.turret;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.TurretSubsystemV4;

@Config
public class TurretAimControllerV77 {

    public enum Mode {
        COMBINED,
        PEDRO_ONLY,
        VISION_ONLY
    }

    private final DriveSubsystem drive;
    private final TurretSubsystemV4 turret;
    private final TurretVisionV5 vision;

    // ==========================================
    // APRILTAGS ALIANZA ROJA (COORDENADAS PEDRO PATHING)
    // ==========================================
    public static double TAG36_X = 60.18;
    public static double TAG36_Y = 57.68;

    public static double TAG35_X = 55.59;
    public static double TAG35_Y = 56.34;

    public static double TAG31_X = 59.99;
    public static double TAG31_Y = 82.95;

    public static double TAG32_X = 55.21;
    public static double TAG32_Y = 83.15;

    // ==========================================
    // APRILTAGS ALIANZA AZUL (COORDENADAS PEDRO PATHING)
    // ==========================================
    public static double TAG39_X = 82.97;
    public static double TAG39_Y = 56.54;

    public static double TAG40_X = 87.37;
    public static double TAG40_Y = 55.39;

    public static double TAG44_X = 81.43;
    public static double TAG44_Y = 82.57;

    public static double TAG43_X = 87.56;
    public static double TAG43_Y = 82.76;

    // ==========================================
    // OFFSET ANGULAR EN 0.0 PARA APUNTAR DIRECTO AL SPOT/TAG
    // ==========================================
    public static double TAG36_AIM_OFFSET_DEG = 0.0;
    public static double TAG35_AIM_OFFSET_DEG = 0.0;
    public static double TAG31_AIM_OFFSET_DEG = 0.0;
    public static double TAG32_AIM_OFFSET_DEG = 0.0;

    public static double TAG39_AIM_OFFSET_DEG = 0.0;
    public static double TAG40_AIM_OFFSET_DEG = 0.0;
    public static double TAG44_AIM_OFFSET_DEG = 0.0;
    public static double TAG43_AIM_OFFSET_DEG = 0.0;

    // ==========================================
    // AJUSTES DE TRACKING RÁPIDO CON LIMELIGHT
    // ==========================================
    public static double TURRET_DIRECTION_SIGN = -1.0;
    public static double TX_SIGN = -1.0;
    public static double TURRET_FIELD_ZERO_DEG = 0.0;

    public static double TX_DEADBAND = 0.9;
    public static double MAX_VISION_OFFSET = 28.0; // Mayor margen para absorber deriva de odometria

    // Kalman rápido: corrige el error de la Limelight en 2-3 frames
    public static double KALMAN_Q = 0.55;
    public static double KALMAN_R = 0.45;

    public static double MAX_TARGET_RATE_DEG_S = 620.0;
    public static double VISION_ONLY_KP = 0.75;
    public static double MAX_VISION_AGE_MS = 200.0;

    private Mode mode = Mode.COMBINED;
    private boolean enabled = false;
    private String status = "DISABLED";

    private int selectedTag = -1;
    private double baseTarget = 0.0;
    private double visionOffset = 0.0;
    private double kalmanP = 2.0;

    private double lastCommandTarget = Double.NaN;
    private double lastHeading = Double.NaN;
    private double filteredHeadingVelocity = 0.0;
    private long lastUpdateNs = 0;

    private boolean validPedroTarget = false;
    private boolean validVisionTarget = false;

    public TurretAimControllerV77(
            DriveSubsystem drive,
            TurretSubsystemV4 turret,
            TurretVisionV5 vision) {
        this.drive = drive;
        this.turret = turret;
        this.vision = vision;
    }

    private double[] targetFor(int id) {
        switch (id) {
            case 36: return new double[]{TAG36_X, TAG36_Y};
            case 35: return new double[]{TAG35_X, TAG35_Y};
            case 31: return new double[]{TAG31_X, TAG31_Y};
            case 32: return new double[]{TAG32_X, TAG32_Y};
            case 39: return new double[]{TAG39_X, TAG39_Y};
            case 40: return new double[]{TAG40_X, TAG40_Y};
            case 44: return new double[]{TAG44_X, TAG44_Y};
            case 43: return new double[]{TAG43_X, TAG43_Y};
            default: return null;
        }
    }

    private double getAimOffsetFor(int id) {
        switch (id) {
            case 36: return TAG36_AIM_OFFSET_DEG;
            case 35: return TAG35_AIM_OFFSET_DEG;
            case 31: return TAG31_AIM_OFFSET_DEG;
            case 32: return TAG32_AIM_OFFSET_DEG;
            case 39: return TAG39_AIM_OFFSET_DEG;
            case 40: return TAG40_AIM_OFFSET_DEG;
            case 44: return TAG44_AIM_OFFSET_DEG;
            case 43: return TAG43_AIM_OFFSET_DEG;
            default: return 0.0;
        }
    }

    public void setMode(Mode newMode) {
        if (newMode == null || newMode == mode) return;
        mode = newMode;
        if (enabled) resetTracking();
    }

    public Mode getMode() { return mode; }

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
        kalmanP = 2.5; // Alta ganancia inicial para enganchar el Tag al instante
    }

    private void resetTracking() {
        baseTarget = turret.getAngle();
        resetVisionLock();
        selectedTag = vision.getSelectedTag();
        lastHeading = Double.NaN;
        filteredHeadingVelocity = 0.0;
        lastCommandTarget = turret.getAngle();
        lastUpdateNs = System.nanoTime();
        validPedroTarget = false;
        validVisionTarget = false;
        status = "READY";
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
        double min = TurretSubsystemV4.MIN_ANGLE_DEG;
        double max = TurretSubsystemV4.MAX_ANGLE_DEG;

        double best = Double.NaN;
        double bestDistance = Double.POSITIVE_INFINITY;

        for (int k = -2; k <= 2; k++) {
            double candidate = desired + 360.0 * k;
            if (candidate >= min && candidate <= max) {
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
        double midDeadzone = (max + (min + 360.0)) / 2.0;

        if (current < 0) {
            return (norm360 < midDeadzone - 12.0) ? max : min;
        } else {
            return (norm360 > midDeadzone + 12.0) ? min : max;
        }
    }

    private boolean usableVision() {
        if (!vision.hasTarget()) return false;
        double tx = vision.getTx();
        double age = vision.getAgeMs();
        return Double.isFinite(tx)
                && Double.isFinite(age)
                && age >= 0
                && age <= MAX_VISION_AGE_MS;
    }

    public void update() {
        if (!enabled) return;

        if (turret.isFault()) {
            disable();
            status = "TURRET_FAULT";
            return;
        }

        long now = System.nanoTime();
        double dt = (now - lastUpdateNs) * 1e-9;
        lastUpdateNs = now;

        if (!Double.isFinite(dt) || dt < 0.001 || dt > 0.15) {
            dt = 0.02;
        }

        int currentTag = vision.getSelectedTag();
        if (currentTag != selectedTag) {
            selectedTag = currentTag;
            resetVisionLock();
            lastHeading = Double.NaN;
            filteredHeadingVelocity = 0.0;
        }

        double robotX = drive.getX();
        double robotY = drive.getY();
        double heading = drive.getHeadingDegrees();
        double currentAngle = turret.getAngle();

        double[] target = targetFor(selectedTag);
        double aimOffsetDeg = getAimOffsetFor(selectedTag);

        validPedroTarget = false;
        validVisionTarget = usableVision();

        double pedroTarget = currentAngle;
        double velocityFF = 0.0;

        if (target != null
                && Double.isFinite(robotX)
                && Double.isFinite(robotY)
                && Double.isFinite(heading)) {

            double dx = target[0] - robotX;
            double dy = target[1] - robotY;

            if (Math.hypot(dx, dy) > 0.01) {
                validPedroTarget = true;
                double fieldAngle = Math.toDegrees(Math.atan2(dy, dx));

                pedroTarget = TURRET_DIRECTION_SIGN *
                        (fieldAngle - heading - TURRET_FIELD_ZERO_DEG)
                        + aimOffsetDeg;

                if (Double.isFinite(lastHeading)) {
                    double headingDelta = wrap180(heading - lastHeading);
                    double headingVelocity = Range.clip(headingDelta / dt, -500, 500);
                    filteredHeadingVelocity = 0.65 * filteredHeadingVelocity + 0.35 * headingVelocity;
                }

                lastHeading = heading;
                velocityFF = -TURRET_DIRECTION_SIGN * filteredHeadingVelocity;
            }
        }

        double desired = currentAngle;

        switch (mode) {
            case PEDRO_ONLY:
                if (!validPedroTarget) {
                    status = "NO_PEDRO_TARGET";
                    holdTarget();
                    return;
                }
                visionOffset = 0;
                desired = pedroTarget;
                status = "PEDRO_TRACKING";
                break;

            case VISION_ONLY:
                velocityFF = 0;
                visionOffset = 0;
                if (!validVisionTarget) {
                    status = "NO_VISION_TARGET";
                    holdTarget();
                    return;
                }
                double visionTx = vision.getTx();
                if (Math.abs(visionTx) > TX_DEADBAND) {
                    desired = currentAngle + TX_SIGN * visionTx * VISION_ONLY_KP + aimOffsetDeg;
                    status = "VISION_TRACKING";
                } else {
                    desired = currentAngle;
                    status = "VISION_CENTERED";
                }
                break;

            case COMBINED:
            default:
                if (!validPedroTarget) {
                    status = "NO_PEDRO_TARGET";
                    holdTarget();
                    return;
                }

                kalmanP += KALMAN_Q * dt;

                if (turret.isAtLimit()) {
                    resetVisionLock();
                } else if (validVisionTarget && vision.isNewFrame()) {
                    double tx = vision.getTx();
                    if (Math.abs(tx) > TX_DEADBAND) {
                        double measuredOffset = (currentAngle - pedroTarget) + (TX_SIGN * tx);
                        double K = kalmanP / (kalmanP + KALMAN_R);
                        visionOffset = visionOffset + K * (measuredOffset - visionOffset);
                        kalmanP = (1.0 - K) * kalmanP;

                        visionOffset = Range.clip(visionOffset, -MAX_VISION_OFFSET, MAX_VISION_OFFSET);
                        status = "KALMAN_LOCKED";
                    } else {
                        status = "COMBINED_CENTERED";
                    }
                } else if (!validVisionTarget) {
                    status = "PEDRO_FALLBACK";
                }

                desired = pedroTarget + visionOffset;
                break;
        }

        double safe = safeEquivalent(desired, currentAngle);
        if (!Double.isFinite(lastCommandTarget)) {
            lastCommandTarget = currentAngle;
        }

        if (Math.abs(safe - lastCommandTarget) > 150.0) {
            lastCommandTarget = safe;
            status = "UNWINDING_TURRET";
        } else {
            double maxStep = MAX_TARGET_RATE_DEG_S * dt;
            lastCommandTarget += Range.clip(safe - lastCommandTarget, -maxStep, maxStep);
        }

        lastCommandTarget = Range.clip(
                lastCommandTarget,
                TurretSubsystemV4.MIN_ANGLE_DEG,
                TurretSubsystemV4.MAX_ANGLE_DEG
        );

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

        target = Range.clip(target, TurretSubsystemV4.MIN_ANGLE_DEG, TurretSubsystemV4.MAX_ANGLE_DEG);
        baseTarget = target;
        lastCommandTarget = target;

        turret.setTarget(target);
        turret.update();
    }

    public boolean isEnabled() { return enabled; }
    public String getStatus() { return status; }
    public double getBaseTarget() { return baseTarget; }
    public double getVisionOffset() { return visionOffset; }
    public int getSelectedTag() { return selectedTag; }
    public boolean hasValidPedroTarget() { return validPedroTarget; }
    public boolean hasValidVisionTarget() { return validVisionTarget; }
    public double getChassisAngularVelocity() { return filteredHeadingVelocity; }
}
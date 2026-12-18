package org.firstinspires.ftc.teamcode.Commands.turret;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;

public class TurretVisionV6 {

    public static class VisibleTag {
        public final int id;
        public final double tx;
        public final double ty;
        public final double ta;
        public final double distanceMeters;

        public VisibleTag(int id, double tx, double ty, double ta, double distanceMeters) {
            this.id = id;
            this.tx = tx;
            this.ty = ty;
            this.ta = ta;
            this.distanceMeters = distanceMeters;
        }
    }

    private final Limelight3A limelight;
    private AprilTagCluster activeCluster = new AprilTagCluster(AprilTagCluster.ClusterType.RED_AUDIENCE_BOTTOM);

    private final List<VisibleTag> visibleClusterTags = new ArrayList<>();
    private double lastAgeMs = 9999.0;
    private boolean newFrame = false;
    private double ageMs = 9999.0;

    public TurretVisionV6(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
    }

    public void start() {
        limelight.start();
    }

    public void stop() {
        limelight.stop();
    }

    public void setCluster(AprilTagCluster.ClusterType type) {
        if (type != null && (activeCluster == null || activeCluster.getType() != type)) {
            activeCluster = new AprilTagCluster(type);
            visibleClusterTags.clear();
        }
    }

    public AprilTagCluster getCluster() {
        return activeCluster;
    }

    public void update() {
        visibleClusterTags.clear();
        newFrame = false;

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            ageMs = 9999.0;
            lastAgeMs = 9999.0;
            return;
        }

        ageMs = result.getStaleness();
        if (ageMs < lastAgeMs || ageMs < 15.0) {
            newFrame = true;
        }
        lastAgeMs = ageMs;

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials == null || fiducials.isEmpty()) return;

        for (LLResultTypes.FiducialResult f : fiducials) {
            int id = f.getFiducialId();
            if (activeCluster.containsTag(id)) {
                double distM = Double.NaN;
                try {
                    if (f.getTargetPoseCameraSpace() != null && f.getTargetPoseCameraSpace().getPosition() != null) {
                        double x = f.getTargetPoseCameraSpace().getPosition().x;
                        double y = f.getTargetPoseCameraSpace().getPosition().y;
                        double z = f.getTargetPoseCameraSpace().getPosition().z;
                        distM = Math.hypot(Math.hypot(x, y), z);
                    }
                } catch (Exception ignored) {
                }

                visibleClusterTags.add(new VisibleTag(
                        id,
                        f.getTargetXDegrees(),
                        f.getTargetYDegrees(),
                        f.getTargetArea(),
                        distM
                ));
            }
        }
    }

    public List<VisibleTag> getVisibleClusterTags() {
        return visibleClusterTags;
    }

    public int getVisibleCount() {
        return visibleClusterTags.size();
    }

    public boolean hasTarget() {
        return !visibleClusterTags.isEmpty();
    }

    public boolean isNewFrame() {
        return newFrame;
    }

    public double getAgeMs() {
        return ageMs;
    }

    /**
     * Devuelve el tag visible mas cercano al centro de la camara (menor |tx|) para telemetria o reubicacion.
     */
    public VisibleTag getBestVisibleTag() {
        if (visibleClusterTags.isEmpty()) return null;
        VisibleTag best = visibleClusterTags.get(0);
        for (VisibleTag t : visibleClusterTags) {
            if (Math.abs(t.tx) < Math.abs(best.tx)) {
                best = t;
            }
        }
        return best;
    }

    public String getDetectedIdsSummary() {
        if (visibleClusterTags.isEmpty()) return "NINGUNO";
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < visibleClusterTags.size(); i++) {
            if (i > 0) sb.append(",");
            sb.append(visibleClusterTags.get(i).id);
        }
        return sb.toString();
    }
}
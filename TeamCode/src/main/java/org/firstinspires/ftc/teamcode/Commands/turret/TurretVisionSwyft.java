package org.firstinspires.ftc.teamcode.Commands.turret;

import android.util.Size;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

@Config
public class TurretVisionSwyft {

    public static double BEARING_SIGN = 1.0;
    public static double TAG_SIZE_INCHES = 5.0;

    // Control de exposicion seguro (en microsegundos) para bajar brillo en mucha luz
    public static boolean MANUAL_EXPOSURE = true;
    public static long EXPOSURE_US = 200; // 0.5 ms (prueba entre 100 y 2500 en Dashboard)
    public static int GAIN = 0;
    public static boolean AE_PRIORITY = false;

    // Correccion digital de luz excesiva (1.0 = sin cambio, 1.8 - 2.6 = oscurece paredes blancas)
    public static double GAMMA_DARKEN = 2.6;

    private final VisionPortal visionPortal;
    private final AprilTagProcessor aprilTag;
    private AprilTagCluster activeCluster = new AprilTagCluster(AprilTagCluster.ClusterType.RED_AUDIENCE_BOTTOM);

    private final List<TurretVisionV6.VisibleTag> visibleClusterTags = new ArrayList<>();
    private final List<Integer> allDetectedIds = new ArrayList<>();
    private long lastTimestampNs = -1;
    private boolean newFrame = false;
    private double ageMs = 9999.0;

    private boolean lastManualMode = false;
    private long lastAppliedExpUs = -1;
    private int lastAppliedGain = -1;
    private double lastLutGamma = -1.0;
    private final Mat gammaLut = new Mat(1, 256, CvType.CV_8U);
    private String camLimitsDebug = "SIN_LEER";

    private Method getIdMethod = null;
    private Field idField = null;
    private Method getFtcPoseMethod = null;
    private Field ftcPoseField = null;
    private boolean reflectionInitialized = false;

    public TurretVisionSwyft(HardwareMap hardwareMap) {
        AprilTagLibrary.Builder libBuilder = new AprilTagLibrary.Builder();
        for (int id = 0; id <= 50; id++) {
            libBuilder.addTag(id, "Tag_" + id, TAG_SIZE_INCHES, DistanceUnit.INCH);
        }

        // Intrinsics nativos exactos de fabrica a 1280x800
        aprilTag = new AprilTagProcessor.Builder()
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(libBuilder.build())
                .setLensIntrinsics(799.494952, 799.832060, 644.011016, 447.804766)
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(false)
                .setDrawCubeProjection(false)
                .build();

        // Decimation 2 = ~30 FPS con respuesta ultra rapida y deteccion completa en toda la cancha
        aprilTag.setDecimation(2);

        // Procesador previo que reduce el resplandor blanco antes de que AprilTag lea los cuadros
        VisionProcessor antiGlareProcessor = new VisionProcessor() {
            @Override
            public void init(int width, int height, org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration calibration) {}

            @Override
            public Object processFrame(Mat frame, long captureTimeNanos) {
                if (GAMMA_DARKEN > 1.02) {
                    updateGammaLutIfNeeded(GAMMA_DARKEN);
                    Core.LUT(frame, gammaLut, frame);
                }
                return null;
            }

            @Override
            public void onDrawFrame(android.graphics.Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {}
        };

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(1280, 800))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(antiGlareProcessor)
                .addProcessor(aprilTag)
                .build();
    }

    private void updateGammaLutIfNeeded(double gamma) {
        if (Math.abs(gamma - lastLutGamma) < 0.01) return;
        byte[] lutData = new byte[256];
        for (int i = 0; i < 256; i++) {
            double normalized = i / 255.0;
            int corrected = (int) Math.round(Math.pow(normalized, gamma) * 255.0);
            lutData[i] = (byte) Math.max(0, Math.min(255, corrected));
        }
        gammaLut.put(0, 0, lutData);
        lastLutGamma = gamma;
    }

    private void syncCameraControls() {
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) return;
        if (lastManualMode == MANUAL_EXPOSURE
                && lastAppliedExpUs == EXPOSURE_US
                && lastAppliedGain == GAIN) {
            return;
        }

        try {
            ExposureControl exp = visionPortal.getCameraControl(ExposureControl.class);
            if (exp != null) {
                long minUs = exp.getMinExposure(TimeUnit.MICROSECONDS);
                long maxUs = exp.getMaxExposure(TimeUnit.MICROSECONDS);
                camLimitsDebug = "Exp[" + minUs + ".." + maxUs + " us]";

                try { exp.setAePriority(AE_PRIORITY); } catch (Exception ignored) {}

                if (MANUAL_EXPOSURE) {
                    if (exp.getMode() != ExposureControl.Mode.Manual) {
                        exp.setMode(ExposureControl.Mode.Manual);
                    }
                    long clampedUs = Math.max(minUs, Math.min(maxUs, EXPOSURE_US));
                    exp.setExposure(clampedUs, TimeUnit.MICROSECONDS);
                } else {
                    if (exp.getMode() != ExposureControl.Mode.Auto) {
                        exp.setMode(ExposureControl.Mode.Auto);
                    }
                }
            }

            GainControl gainCtrl = visionPortal.getCameraControl(GainControl.class);
            if (gainCtrl != null && MANUAL_EXPOSURE) {
                int minG = gainCtrl.getMinGain();
                int maxG = gainCtrl.getMaxGain();
                int clampedG = Math.max(minG, Math.min(maxG, GAIN));
                gainCtrl.setGain(clampedG);
                camLimitsDebug += " Gain[" + minG + ".." + maxG + "]";
            }

            lastManualMode = MANUAL_EXPOSURE;
            lastAppliedExpUs = EXPOSURE_US;
            lastAppliedGain = GAIN;
        } catch (Exception e) {
            camLimitsDebug = "ERR_UVC";
        }
    }

    private void initReflectionIfNeeded(AprilTagDetection sample) {
        if (reflectionInitialized || sample == null) return;
        Class<?> cls = sample.getClass();
        try { getIdMethod = cls.getMethod("getId"); } catch (Exception ignored) {}
        if (getIdMethod == null) {
            try { idField = cls.getField("id"); } catch (Exception ignored) {}
        }
        try { getFtcPoseMethod = cls.getMethod("getFtcPose"); } catch (Exception ignored) {}
        if (getFtcPoseMethod == null) {
            try { ftcPoseField = cls.getField("ftcPose"); } catch (Exception ignored) {}
        }
        reflectionInitialized = true;
    }

    private int extractId(AprilTagDetection d) {
        try {
            if (getIdMethod != null) return (int) getIdMethod.invoke(d);
            if (idField != null) return idField.getInt(d);
        } catch (Exception ignored) {}
        return -1;
    }

    private double[] extractRangeBearingElevation(AprilTagDetection d) {
        try {
            Object pose = (getFtcPoseMethod != null) ? getFtcPoseMethod.invoke(d)
                    : (ftcPoseField != null) ? ftcPoseField.get(d) : null;
            if (pose == null) return null;

            Class<?> pCls = pose.getClass();
            double range = readDoubleMember(pose, pCls, "getRange", "range");
            double bearing = readDoubleMember(pose, pCls, "getBearing", "bearing");
            double elevation = readDoubleMember(pose, pCls, "getElevation", "elevation");
            return new double[]{range, bearing, elevation};
        } catch (Exception ignored) {}
        return null;
    }

    private double readDoubleMember(Object target, Class<?> cls, String getterName, String fieldName) {
        try {
            Method m = cls.getMethod(getterName);
            Object val = m.invoke(target);
            if (val instanceof Number) return ((Number) val).doubleValue();
        } catch (Exception ignored) {}
        try {
            Field f = cls.getField(fieldName);
            return f.getDouble(target);
        } catch (Exception ignored) {}
        return Double.NaN;
    }

    public void start() {
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            visionPortal.resumeStreaming();
        }
        syncCameraControls();
    }

    public void stop() {
        visionPortal.close();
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
        syncCameraControls();
        visibleClusterTags.clear();
        allDetectedIds.clear();
        newFrame = false;

        List<AprilTagDetection> detections = aprilTag.getDetections();
        long nowNs = System.nanoTime();

        if (detections == null || detections.isEmpty()) {
            ageMs = (lastTimestampNs > 0) ? (nowNs - lastTimestampNs) * 1e-6 : 9999.0;
            return;
        }

        newFrame = true;
        lastTimestampNs = nowNs;
        ageMs = 15.0;

        for (AprilTagDetection d : detections) {
            initReflectionIfNeeded(d);
            int id = extractId(d);
            allDetectedIds.add(id);

            if (activeCluster.containsTag(id)) {
                double distM = Double.NaN;
                double txDeg = 0.0;
                double tyDeg = 0.0;

                double[] rbe = extractRangeBearingElevation(d);
                if (rbe != null) {
                    if (Double.isFinite(rbe[0])) {
                        distM = rbe[0] * 0.0254;
                    }
                    if (Double.isFinite(rbe[1])) {
                        txDeg = BEARING_SIGN * rbe[1];
                    }
                    if (Double.isFinite(rbe[2])) {
                        tyDeg = rbe[2];
                    }
                }

                visibleClusterTags.add(new TurretVisionV6.VisibleTag(
                        id,
                        txDeg,
                        tyDeg,
                        0.0,
                        distM
                ));
            }
        }
    }

    public List<TurretVisionV6.VisibleTag> getVisibleClusterTags() { return visibleClusterTags; }
    public int getVisibleCount() { return visibleClusterTags.size(); }
    public boolean hasTarget() { return !visibleClusterTags.isEmpty(); }
    public boolean isNewFrame() { return newFrame; }
    public double getAgeMs() { return ageMs; }
    public String getCameraLimitsDebug() { return camLimitsDebug; }

    public TurretVisionV6.VisibleTag getBestVisibleTag() {
        if (visibleClusterTags.isEmpty()) return null;
        TurretVisionV6.VisibleTag best = visibleClusterTags.get(0);
        for (TurretVisionV6.VisibleTag t : visibleClusterTags) {
            if (Math.abs(t.tx) < Math.abs(best.tx)) {
                best = t;
            }
        }
        return best;
    }

    public String getDetectedIdsSummary() {
        if (!visibleClusterTags.isEmpty()) {
            StringBuilder sb = new StringBuilder();
            for (int i = 0; i < visibleClusterTags.size(); i++) {
                if (i > 0) sb.append(",");
                sb.append(visibleClusterTags.get(i).id);
            }
            return sb.toString();
        }
        if (!allDetectedIds.isEmpty()) {
            return "FUERA_CLUSTER:" + allDetectedIds.toString();
        }
        return "NINGUNO";
    }
}
package org.firstinspires.ftc.teamcode.OpModes.Pruebas.torreta;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.*;
import org.firstinspires.ftc.teamcode.Commands.drive.MecanumDriveCmd;
import org.firstinspires.ftc.teamcode.Commands.intake.IntakeCommand;
import org.firstinspires.ftc.teamcode.Commands.rampa.RampaCommand;
import org.firstinspires.ftc.teamcode.Commands.turret.AprilTagCluster;
import org.firstinspires.ftc.teamcode.Commands.turret.TurretVisionSwyft;
import org.firstinspires.ftc.teamcode.Commands.turret.TurretVisionV6;
import org.firstinspires.ftc.teamcode.Commands.turret.TurretAimClusterController;

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "BIOBUZZ TELEOP - ROJO V2", group = "Competencia")
public class BioBuzzTeleOpRojoV2 extends OpMode {

    public static double START_X = 44.5916;
    public static double START_Y = 9.0788;
    public static double START_HEADING = 90.0;

    // Presets manuales Rojo (G1 Izq: Abajo, G1 Der: Arriba)
    public static double PRESET1_X = 46.0, PRESET1_Y = 13.0, PRESET1_HEADING = 90.0;
    public static double PRESET2_X = 46.0, PRESET2_Y = 131.0, PRESET2_HEADING = -90.0;

    public static double MANUAL_SHOT_TPS = 740.0;
    public static int MANUAL_SHOT_HOOD_LEVEL = 5;
    public static double SHOOTING_DRIVE_SCALE = 0.60;

    public static double FIELD_SIZE = 144.0;
    public static double FIELD_MID_Y = 72.0;
    private static final double FIELD_HALF = 72.0;

    public static double ZONE_HYSTERESIS = 2.0;
    public static double IDLE_TPS = 600.0;
    public static double RT_THRESHOLD = 0.20;
    public static double HOOD_HYSTERESIS = 0.15;
    public static double MAX_TABLE_DISTANCE_IN = 144.0;

    private DriveSubsystem drive;
    private MecanumDriveCmd driveCmd;
    private TurretSubsystemV4 turret;
    private TurretVisionSwyft vision;
    private TurretAimClusterController aim;
    private IntakeSubsystem intake;
    private IntakeCommand intakeCmd;
    private ShooterSubsystem shooter;
    private HoodSubsystem hood;
    private RampaSubsystem rampa;
    private RampaCommand rampaCmd;
    private GobildaLedSubsystem leds;
    private FtcDashboard dashboard;

    private List<LynxModule> allHubs = new ArrayList<>();

    private boolean isUpperHalf = false;
    private AprilTagCluster.ClusterType activeClusterType = AprilTagCluster.ClusterType.RED_AUDIENCE_BOTTOM;
    private String poseSource = "DEFAULT";
    private String relocStatus = "LISTO";

    private boolean tracking = false;
    private int activePresetMode = 0;

    // Estado de busqueda/auto-centrado rapido (G1 Dpad Arriba)
    private boolean autoCenterSeeking = false;
    private long seekStartNs = 0L;
    private double seekCenterAngle = 0.0;

    private boolean previousB = false;
    private boolean previousStart = false;
    private boolean previousBack = false;
    private boolean previousUp = false;
    private boolean previousDown = false;
    private boolean previousLeft = false;
    private boolean previousRight = false;
    private boolean previousRelocalize = false;
    private boolean previousG1Left = false;
    private boolean previousG1Right = false;
    private boolean previousG1Up = false;
    private boolean previousG1LB = false;

    private int hoodLevel = 3;
    private double globalTPSOffset = 0.0;
    private double requestedTPS = IDLE_TPS;

    private int lastBallCount = 0;
    private long redFlashUntilMs = 0L;

    private boolean validTable = false;
    private ShooterTableRojo.Result interpolation;

    @Override
    public void init() {
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        drive = new DriveSubsystem(hardwareMap);
        turret = new TurretSubsystemV4(hardwareMap);

        double initX = START_X;
        double initY = START_Y;
        double initH = START_HEADING;

        if (PoseStorage.hasAutoPose
                && PoseStorage.autoEndX >= 0.0 && PoseStorage.autoEndX <= FIELD_SIZE
                && PoseStorage.autoEndY >= 0.0 && PoseStorage.autoEndY <= FIELD_SIZE) {
            initX = PoseStorage.autoEndX;
            initY = PoseStorage.autoEndY;
            initH = PoseStorage.autoEndHeadingDeg;
            poseSource = "AUTONOMO";
        } else {
            poseSource = "DEFAULT";
        }
        drive.setInitialPose(initX, initY, initH);

        driveCmd = new MecanumDriveCmd(
                drive,
                () -> -gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x,
                () -> -gamepad1.right_stick_x
        );

        vision = new TurretVisionSwyft(hardwareMap);
        aim = new TurretAimClusterController(drive, turret, vision);
        aim.setMode(TurretAimClusterController.Mode.COMBINED);

        isUpperHalf = (initY > FIELD_MID_Y);
        activeClusterType = isUpperHalf
                ? AprilTagCluster.ClusterType.RED_SCORING_TOP
                : AprilTagCluster.ClusterType.RED_AUDIENCE_BOTTOM;
        vision.setCluster(activeClusterType);

        intake = new IntakeSubsystem(hardwareMap);
        intakeCmd = new IntakeCommand(intake);

        rampa = new RampaSubsystem(hardwareMap);
        rampaCmd = new RampaCommand(rampa);

        shooter = new ShooterSubsystem(hardwareMap);
        shooter.setTargetTPS(IDLE_TPS);
        shooter.setEnabled(false);

        hood = new HoodSubsystem(hardwareMap);
        hoodLevel = 3;
        hood.setIndex(hoodLevel - 1);

        leds = new GobildaLedSubsystem(hardwareMap);
        leds.setRainbow();

        dashboard = FtcDashboard.getInstance();

        telemetry.addLine("BIOBUZZ TELEOP ROJO V2 LISTO [" + poseSource + "]");
        telemetry.addData("Pose Inicial", "X: %.2f | Y: %.2f | H: %.1f° | Cluster: %s",
                initX, initY, initH, vision.getCluster().getShortName());
        telemetry.addLine("AUTO-TRACKING ACTIVO AL INICIAR TELEOP");
        telemetry.addLine("G1 LB: RESET A AUTO START (44.59, 9.08, 90°)");
        telemetry.addLine("G1 Arriba: AUTO-CENTRAR TORRETA | G1 Abajo: Reubicar con Tag");
        telemetry.addLine("G1 Izq: Apuntar Rojo Abajo | G1 Der: Apuntar Rojo Arriba");
        telemetry.addLine("G2 B: Pausar/Reanudar Torreta | G2 Start: Torreta a 0° | G2 X: Reversa Intake");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        if (leds != null) {
            leds.update();
        }
    }

    @Override
    public void start() {
        vision.setCluster(activeClusterType);
        vision.start();

        rampaCmd.subir();

        shooter.setTargetTPS(IDLE_TPS);
        shooter.setEnabled(true);

        // Activar seguimiento automatico de la torreta desde el segundo 0 del TeleOp
        enableTurretTrackingNow();
        autoCenterSeeking = false;
        activePresetMode = 0;

        lastBallCount = intake != null ? intake.getBallCount() : 0;
        redFlashUntilMs = 0L;

        if (leds != null) {
            leds.setYellowWithAllianceChase(GobildaLedSubsystem.LedColor.RED);
        }
    }

    private void freezeTurretAtCurrentAngle() {
        autoCenterSeeking = false;
        if (aim.isEnabled()) aim.disable();
        tracking = false;
        turret.clearFault();
        turret.enableHold();
        turret.setVelocityFeedforward(0);
        turret.setTarget(turret.getAngle());
    }

    private void enableTurretTrackingNow() {
        turret.clearFault();
        aim.setMode(TurretAimClusterController.Mode.COMBINED);
        aim.resetVisionLock();
        aim.enable();
        tracking = aim.isEnabled();
    }

    private void checkHardResetToAutoStart() {
        boolean g1LB = gamepad1.left_bumper;
        if (g1LB && !previousG1LB) {
            autoCenterSeeking = false;
            activePresetMode = 0;

            drive.setInitialPose(START_X, START_Y, START_HEADING);
            PoseStorage.savePose(START_X, START_Y, START_HEADING);

            isUpperHalf = (START_Y > FIELD_MID_Y);
            activeClusterType = isUpperHalf
                    ? AprilTagCluster.ClusterType.RED_SCORING_TOP
                    : AprilTagCluster.ClusterType.RED_AUDIENCE_BOTTOM;
            vision.setCluster(activeClusterType);

            turret.clearFault();
            aim.resetVisionLock();
            enableTurretTrackingNow();

            poseSource = "RESET_AUTO_START";
            relocStatus = String.format("LB RESET -> (%.2f, %.2f, %.0f°)",
                    START_X, START_Y, START_HEADING);
            gamepad1.rumble(1.0, 1.0, 220);
        }
        previousG1LB = g1LB;
    }

    private boolean tryRelocalizeFromVisibleTag(double maxJumpInches) {
        TurretVisionV6.VisibleTag bestTag = vision.getBestVisibleTag();
        if (bestTag == null || !Double.isFinite(bestTag.distanceMeters)
                || bestTag.distanceMeters <= 0.2 || bestTag.distanceMeters >= 5.5) {
            return false;
        }

        double distIn = bestTag.distanceMeters * 39.3700787;
        double[] tagCoords = vision.getCluster().getTagCoords(bestTag.id);
        if (tagCoords == null) return false;

        double heading = drive.getHeadingDegrees();
        double turretAngle = turret.getAngle();

        double angleToTagDeg = heading
                + (TurretAimClusterController.TURRET_DIRECTION_SIGN * turretAngle)
                + (TurretAimClusterController.TX_SIGN * bestTag.tx);
        double rad = Math.toRadians(angleToTagDeg);

        double correctedX = tagCoords[0] - distIn * Math.cos(rad);
        double correctedY = tagCoords[1] - distIn * Math.sin(rad);

        double jumpDist = Math.hypot(correctedX - drive.getX(), correctedY - drive.getY());
        if (correctedX >= 0.0 && correctedX <= FIELD_SIZE
                && correctedY >= 0.0 && correctedY <= FIELD_SIZE
                && jumpDist <= maxJumpInches) {
            drive.setInitialPose(correctedX, correctedY, heading);
            aim.resetVisionLock();
            poseSource = "AUTO-CENTRADO (TAG " + bestTag.id + ")";
            relocStatus = String.format("CENTRADO -> (%.1f, %.1f)", correctedX, correctedY);
            return true;
        }
        return false;
    }

    private void checkAutoCenterButton() {
        boolean g1Up = gamepad1.dpad_up;

        if (g1Up && !previousG1Up) {
            activePresetMode = 0;
            enableTurretTrackingNow();

            if (tryRelocalizeFromVisibleTag(96.0)) {
                autoCenterSeeking = false;
                gamepad1.rumble(0.9, 0.9, 180);
            } else {
                autoCenterSeeking = true;
                seekStartNs = System.nanoTime();
                seekCenterAngle = turret.getAngle();
                relocStatus = "BUSCANDO TAG PARA CENTRAR...";
                gamepad1.rumble(0.4, 0.4, 120);
            }
        }
        previousG1Up = g1Up;

        if (autoCenterSeeking) {
            double elapsed = (System.nanoTime() - seekStartNs) * 1e-9;

            if (vision.getVisibleCount() > 0 && tryRelocalizeFromVisibleTag(96.0)) {
                autoCenterSeeking = false;
                enableTurretTrackingNow();
                gamepad1.rumble(0.9, 0.9, 180);
            } else if (elapsed > 1.4) {
                autoCenterSeeking = false;
                enableTurretTrackingNow();
                relocStatus = "SIN TAG TRAS BARRIDO (USANDO PEDRO)";
            } else {
                double sweepOffset = 28.0 * Math.sin(elapsed * 2.0 * Math.PI * 1.1);
                double seekTarget = Math.max(TurretSubsystemV4.MIN_ANGLE_DEG,
                        Math.min(TurretSubsystemV4.MAX_ANGLE_DEG, seekCenterAngle + sweepOffset));
                if (aim.isEnabled()) aim.disable();
                turret.enableHold();
                turret.setVelocityFeedforward(0);
                turret.setTarget(seekTarget);
                turret.update();
            }
        }
    }

    private void checkDriver1PresetControls() {
        boolean g1Left = gamepad1.dpad_left;
        boolean g1Right = gamepad1.dpad_right;

        // G1 Flecha Izquierda: Punto 1 (46, 13) + Tracking Activo Cluster Rojo Abajo [34-37]
        if (g1Left && !previousG1Left) {
            autoCenterSeeking = false;
            if (activePresetMode == 1) {
                activePresetMode = 0;
                poseSource = "AUTOMATICO (TABLA_ROJO)";
                relocStatus = "TABLA DESBLOQUEADA";
                gamepad1.rumble(0.4, 0.9, 150);
            } else {
                activePresetMode = 1;
                drive.setInitialPose(PRESET1_X, PRESET1_Y, PRESET1_HEADING);
                isUpperHalf = false;
                activeClusterType = AprilTagCluster.ClusterType.RED_AUDIENCE_BOTTOM;
                vision.setCluster(activeClusterType);

                hoodLevel = MANUAL_SHOT_HOOD_LEVEL;
                hood.setIndex(hoodLevel - 1);

                enableTurretTrackingNow();

                poseSource = "FIJO P1 ROJO ABAJO";
                relocStatus = "APUNTANDO ROJO ABAJO [34-37]";
                gamepad1.rumble(0.9, 0.4, 200);
            }
        }

        // G1 Flecha Derecha: Punto 2 (46, 131) + Tracking Activo Cluster Rojo Arriba [33-30]
        if (g1Right && !previousG1Right) {
            autoCenterSeeking = false;
            if (activePresetMode == 2) {
                activePresetMode = 0;
                poseSource = "AUTOMATICO (TABLA_ROJO)";
                relocStatus = "TABLA DESBLOQUEADA";
                gamepad1.rumble(0.4, 0.9, 150);
            } else {
                activePresetMode = 2;
                drive.setInitialPose(PRESET2_X, PRESET2_Y, PRESET2_HEADING);
                isUpperHalf = true;
                activeClusterType = AprilTagCluster.ClusterType.RED_SCORING_TOP;
                vision.setCluster(activeClusterType);

                hoodLevel = MANUAL_SHOT_HOOD_LEVEL;
                hood.setIndex(hoodLevel - 1);

                enableTurretTrackingNow();

                poseSource = "FIJO P2 ROJO ARRIBA";
                relocStatus = "APUNTANDO ROJO ARRIBA [33-30]";
                gamepad1.rumble(0.9, 0.4, 200);
            }
        }

        previousG1Left = g1Left;
        previousG1Right = g1Right;
    }

    private void updateZoneAndCluster() {
        if (activePresetMode == 1) {
            isUpperHalf = false;
            activeClusterType = AprilTagCluster.ClusterType.RED_AUDIENCE_BOTTOM;
            vision.setCluster(activeClusterType);
            return;
        }
        if (activePresetMode == 2) {
            isUpperHalf = true;
            activeClusterType = AprilTagCluster.ClusterType.RED_SCORING_TOP;
            vision.setCluster(activeClusterType);
            return;
        }

        double y = drive.getY();
        if (!Double.isFinite(y)) return;

        if (isUpperHalf) {
            if (y < FIELD_MID_Y - ZONE_HYSTERESIS) isUpperHalf = false;
        } else {
            if (y > FIELD_MID_Y + ZONE_HYSTERESIS) isUpperHalf = true;
        }

        AprilTagCluster.ClusterType nextCluster = isUpperHalf
                ? AprilTagCluster.ClusterType.RED_SCORING_TOP
                : AprilTagCluster.ClusterType.RED_AUDIENCE_BOTTOM;

        if (nextCluster != activeClusterType) {
            activeClusterType = nextCluster;
            vision.setCluster(activeClusterType);
            aim.resetVisionLock();
        }
    }

    private void checkOdometryRelocalize() {
        boolean relocBtn = gamepad1.dpad_down;
        if (relocBtn && !previousRelocalize) {
            if (tryRelocalizeFromVisibleTag(72.0)) {
                gamepad1.rumble(0.8, 0.8, 150);
            } else {
                relocStatus = "SIN TAG VISIBLE DEL CLUSTER";
            }
        }
        previousRelocalize = relocBtn;
    }

    private void updateTPSAdjustment() {
        boolean up = gamepad2.dpad_up;
        boolean down = gamepad2.dpad_down;
        if (up && !previousUp) globalTPSOffset += 5.0;
        if (down && !previousDown) globalTPSOffset -= 2.0;
        previousUp = up;
        previousDown = down;
    }

    private void updateRampaControls() {
        boolean downRamp = gamepad2.dpad_left;
        boolean upRamp = gamepad2.dpad_right;

        if (downRamp && !previousLeft) rampaCmd.bajar();
        if (upRamp && !previousRight) rampaCmd.subir();

        previousLeft = downRamp;
        previousRight = upRamp;

        rampaCmd.execute();
    }

    private void updateInterpolation() {
        if (activePresetMode != 0) {
            validTable = true;
            interpolation = null;
            if (hoodLevel != MANUAL_SHOT_HOOD_LEVEL) {
                hoodLevel = MANUAL_SHOT_HOOD_LEVEL;
                hood.setIndex(hoodLevel - 1);
            }
            return;
        }

        double x = drive.getX();
        double y = drive.getY();

        validTable = false;
        interpolation = null;

        if (!Double.isFinite(x) || !Double.isFinite(y)) return;

        // Consulta la tabla con la posicion proyectada (Shoot-on-the-Move)
        double[] goalCenter = vision.getCluster().getClusterCenter();
        double[] virtualRobot = drive.getVirtualRobotCoordsForShot(goalCenter[0], goalCenter[1]);

        interpolation = ShooterTableRojo.calculate(virtualRobot[0], virtualRobot[1]);
        if (interpolation == null) return;

        validTable = Double.isFinite(interpolation.tps)
                && Double.isFinite(interpolation.nearestDistance)
                && interpolation.nearestDistance <= MAX_TABLE_DISTANCE_IN;

        if (validTable) {
            updateHood(interpolation.hoodInterpolated);
        }
    }

    private void updateHood(double level) {
        if (!Double.isFinite(level)) return;
        int nextLevel = hoodLevel;
        while (nextLevel < 5 && level > nextLevel + 0.5 + HOOD_HYSTERESIS) nextLevel++;
        while (nextLevel > 1 && level < nextLevel - 0.5 - HOOD_HYSTERESIS) nextLevel--;
        if (nextLevel != hoodLevel) {
            hoodLevel = nextLevel;
            hood.setIndex(hoodLevel - 1);
        }
    }

    private void updateTurretControls() {
        boolean b = gamepad2.b;
        boolean home = gamepad2.start;
        boolean reset = gamepad2.back;

        if (reset && !previousBack) {
            autoCenterSeeking = false;
            turret.clearFault();
            aim.resetVisionLock();
        }

        if (home && !previousStart) {
            autoCenterSeeking = false;
            if (aim.isEnabled()) aim.disable();
            tracking = false;
            activePresetMode = 0;
            turret.clearFault();
            turret.enableHold();
            turret.setTarget(0.0);
        }

        if (b && !previousB) {
            autoCenterSeeking = false;
            if (tracking) {
                freezeTurretAtCurrentAngle();
            } else {
                enableTurretTrackingNow();
            }
        }

        previousB = b;
        previousStart = home;
        previousBack = reset;

        if (autoCenterSeeking) return;

        if (tracking && !aim.isEnabled()) tracking = false;

        if (tracking) {
            aim.update();
        } else {
            turret.setVelocityFeedforward(0);
            turret.update();
        }
    }

    private void updateLedAnimations(boolean shooting) {
        if (leds == null) return;

        int ballCount = intake.getBallCount();
        long nowMs = System.currentTimeMillis();

        if (ballCount > lastBallCount) {
            redFlashUntilMs = nowMs + 350L;
        }
        lastBallCount = ballCount;

        if (shooting) {
            leds.setSolid(GobildaLedSubsystem.LedColor.BLUE);
        } else if (nowMs < redFlashUntilMs) {
            leds.setBlink(GobildaLedSubsystem.LedColor.RED);
        } else if (ballCount >= 4) {
            leds.setSolid(GobildaLedSubsystem.LedColor.GREEN);
        } else {
            leds.setYellowWithAllianceChase(GobildaLedSubsystem.LedColor.RED);
        }

        leds.update();
    }

    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        boolean shooting = gamepad2.right_trigger > RT_THRESHOLD;
        driveCmd.setSpeedScale(shooting ? SHOOTING_DRIVE_SCALE : 1.0);

        driveCmd.execute();
        drive.update();

        checkHardResetToAutoStart();
        checkDriver1PresetControls();
        updateTPSAdjustment();
        updateRampaControls();
        updateZoneAndCluster();
        vision.update();
        checkOdometryRelocalize();
        checkAutoCenterButton();
        updateTurretControls();

        if (gamepad2.x) {
            intake.update(false, false, false, false, true);
        } else {
            intakeCmd.execute(
                    gamepad2.y,
                    gamepad2.right_bumper,
                    gamepad2.a,
                    gamepad2.left_bumper,
                    gamepad1,
                    gamepad2
            );
        }

        updateInterpolation();

        if (shooting) {
            if (activePresetMode != 0) {
                requestedTPS = MANUAL_SHOT_TPS + globalTPSOffset;
            } else if (validTable && interpolation != null) {
                requestedTPS = interpolation.tps + globalTPSOffset;
            } else {
                requestedTPS = IDLE_TPS;
            }
        } else {
            requestedTPS = IDLE_TPS;
        }

        shooter.setTargetTPS(Math.max(0.0, requestedTPS));
        shooter.setEnabled(true);
        shooter.update();

        updateLedAnimations(shooting);

        telemetry.addLine("=== BIOBUZZ TELEOP ROJO V2 (AUTO-TRACKING + MOVE) ===");
        telemetry.addData("Pose [" + poseSource + "]", "X: %.1f | Y: %.1f | H: %.1f° | Vel: %.1f in/s",
                drive.getX(), drive.getY(), drive.getHeadingDegrees(), drive.getLinearSpeed());
        telemetry.addData("Auto-Centrar / LB Reset", relocStatus);
        telemetry.addData("Cluster Activo", "%s | Visibles (%d): %s",
                vision.getCluster().getShortName(), vision.getVisibleCount(), vision.getDetectedIdsSummary());
        telemetry.addData("Torreta (G2 B)", tracking ? "ACTIVA (" + aim.getStatus() + ")" : "FIJA / HOLD (" + String.format("%.1f°", turret.getAngle()) + ")");
        telemetry.addData("Turret Ang / Error", "%.1f° / Err: %.2f° (Offset Vis: %.1f°)",
                turret.getAngle(), turret.getError(), aim.getVisionOffset());
        telemetry.addData("Shooter TPS", "%.0f / %.0f (Offset %+.0f)",
                shooter.getActualTPS(), shooter.getTargetTPS(), globalTPSOffset);
        telemetry.addData("Hood Level", "%d / 5", hoodLevel);
        telemetry.addData("Rampa", "%s (Ticks: %d)", rampa.getStatus(), rampa.getTicks());
        telemetry.addData("Pelotas", gamepad2.x ? "REVERSA ACTIVA" : String.valueOf(intake.getBallCount()));
        telemetry.update();

        sendDashboardPacket();
    }

    private void sendDashboardPacket() {
        TelemetryPacket packet = new TelemetryPacket(false);
        Canvas c = packet.fieldOverlay();

        c.setFill("#292929").fillRect(-72, -72, 144, 144);
        c.setStroke("#555555").setStrokeWidth(1);
        for (int i = -72; i <= 72; i += 24) {
            c.strokeLine(i, -72, i, 72);
            c.strokeLine(-72, i, 72, i);
        }
        c.setStroke("#EF4444").setStrokeWidth(2).strokeRect(-72, -72, 144, 144);

        double[] centerCoords = vision.getCluster().getClusterCenter();
        double gx = centerCoords[0];
        double gy = centerCoords[1];

        double rx = drive.getX() - FIELD_HALF;
        double ry = drive.getY() - FIELD_HALF;
        double hRad = drive.getHeadingRadians();

        c.setStroke("#EAB308").setStrokeWidth(2).strokeLine(rx, ry, gx - FIELD_HALF, gy - FIELD_HALF);
        c.setFill("#EF4444").fillCircle(gx - FIELD_HALF, gy - FIELD_HALF, 4);
        c.setStroke("#22C55E").setStrokeWidth(3).strokeCircle(rx, ry, 9);
        c.setStroke("#22C55E").setStrokeWidth(3).strokeLine(rx, ry, rx + 14 * Math.cos(hRad), ry + 14 * Math.sin(hRad));

        packet.put("Alianza", "ROJO V2");
        packet.put("Cluster", vision.getCluster().getShortName());
        packet.put("Tags Visibles", vision.getVisibleCount());
        packet.put("Vel Lineal (in/s)", drive.getLinearSpeed());
        packet.put("TPS Target", shooter.getTargetTPS());
        packet.put("TPS Real", shooter.getActualTPS());
        dashboard.sendTelemetryPacket(packet);
    }

    @Override
    public void stop() {
        if (leds != null) leds.stop();
        if (shooter != null) shooter.stop();
        if (intakeCmd != null) intakeCmd.stop();
        if (rampaCmd != null) rampaCmd.stop();
        if (aim != null) aim.disable();
        if (vision != null) vision.stop();
        if (turret != null) { turret.setVelocityFeedforward(0); turret.disable(); }
        if (driveCmd != null) driveCmd.stop();
    }
}
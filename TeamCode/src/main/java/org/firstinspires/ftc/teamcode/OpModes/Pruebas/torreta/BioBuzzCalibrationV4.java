package org.firstinspires.ftc.teamcode.OpModes.Pruebas.torreta;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.TurretSubsystemV4;
import org.firstinspires.ftc.teamcode.Subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterInterpolation;
import org.firstinspires.ftc.teamcode.Subsystems.HoodSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.RampaSubsystem;

import org.firstinspires.ftc.teamcode.Commands.drive.MecanumDriveCmd;
import org.firstinspires.ftc.teamcode.Commands.turret.AprilTagCluster;
import org.firstinspires.ftc.teamcode.Commands.turret.TurretVisionSwyft;
import org.firstinspires.ftc.teamcode.Commands.turret.TurretVisionV6;
import org.firstinspires.ftc.teamcode.Commands.turret.TurretAimClusterController;
import org.firstinspires.ftc.teamcode.Commands.intake.IntakeCommand;
import org.firstinspires.ftc.teamcode.Commands.rampa.RampaCommand;
import org.firstinspires.ftc.teamcode.Commands.shooter.ShooterTuningCommand;
import org.firstinspires.ftc.teamcode.Commands.shooter.HoodCommand;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

@TeleOp(name = "BIOBUZZ - CALIBRACION V4", group = "Pruebas")
public class BioBuzzCalibrationV4 extends OpMode {

    // =========================================
    // SUBSYSTEMS Y COMMANDS
    // =========================================

    private DriveSubsystem drive;
    private MecanumDriveCmd driveCmd;

    private TurretSubsystemV4 turret;
    private TurretVisionSwyft vision;
    private TurretAimClusterController aim;

    private IntakeSubsystem intake;
    private IntakeCommand intakeCmd;

    private ShooterSubsystem shooter;
    private ShooterTuningCommand shooterCmd;

    private HoodSubsystem hood;
    private HoodCommand hoodCmd;

    private RampaSubsystem rampa;
    private RampaCommand rampaCmd;

    private FtcDashboard dashboard;

    // =========================================
    // POSICION INICIAL Y CLUSTER ACTIVO
    // =========================================

    public static double START_X = 46.0;
    public static double START_Y = 9.0;
    public static double START_HEADING = 90.0;

    private static final double FIELD_HALF = 72.0;

    private static final AprilTagCluster.ClusterType[] ALL_CLUSTERS = {
            AprilTagCluster.ClusterType.RED_AUDIENCE_BOTTOM,
            AprilTagCluster.ClusterType.RED_SCORING_TOP,
            AprilTagCluster.ClusterType.BLUE_AUDIENCE_BOTTOM,
            AprilTagCluster.ClusterType.BLUE_SCORING_TOP
    };
    private int clusterIndex = 0;

    // =========================================
    // MODO INTERPOLACION AUTOMATICA (PRUEBA)
    // =========================================

    private boolean autoInterpEnabled = false;
    private boolean previousAutoInterpBtn = false;

    // =========================================
    // GUARDAR MUESTRAS, TORRETA Y RAMPA
    // =========================================

    private int sampleCount = 0;
    private String lastSaveStatus = "Sin muestras";
    private File csvFile;

    private boolean turretTracking = false;
    private boolean previousB = false;
    private boolean previousStart = false;
    private boolean previousBack = false;
    private boolean previousClusterSwitch = false;

    private boolean previousSave = false;
    private boolean previousRampaDown = false;
    private boolean previousRampaUp = false;

    // =========================================
    // INIT
    // =========================================

    @Override
    public void init() {

        // DRIVE
        drive = new DriveSubsystem(hardwareMap);
        drive.setInitialPose(START_X, START_Y, START_HEADING);

        driveCmd = new MecanumDriveCmd(
                drive,
                () -> -gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x,
                () -> -gamepad1.right_stick_x
        );

        // TURRET + VISION SWYFT + CLUSTERS
        turret = new TurretSubsystemV4(hardwareMap);
        vision = new TurretVisionSwyft(hardwareMap);
        vision.setCluster(ALL_CLUSTERS[clusterIndex]);

        aim = new TurretAimClusterController(drive, turret, vision);
        aim.setMode(TurretAimClusterController.Mode.COMBINED);

        // INTAKE
        intake = new IntakeSubsystem(hardwareMap);
        intakeCmd = new IntakeCommand(intake);

        // RAMPA
        rampa = new RampaSubsystem(hardwareMap);
        rampaCmd = new RampaCommand(rampa);

        // SHOOTER
        shooter = new ShooterSubsystem(hardwareMap);
        shooterCmd = new ShooterTuningCommand(shooter);

        // HOOD
        hood = new HoodSubsystem(hardwareMap);
        hoodCmd = new HoodCommand(hood);

        dashboard = FtcDashboard.getInstance();

        // =====================================
        // ARCHIVO CSV
        // =====================================

        File folder = hardwareMap.appContext.getExternalFilesDir(null);

        if (folder != null) {
            csvFile = new File(folder, "BioBuzzCalibrationV4.csv");

            if (!csvFile.exists()) {
                try (FileWriter writer = new FileWriter(csvFile, true)) {
                    writer.write(
                            "sample,x_in,y_in,heading_deg,"
                                    + "goal_x_in,goal_y_in,"
                                    + "distance_cm,target_tps,"
                                    + "actual_tps,hood_position,"
                                    + "cluster,tag_id,tx_deg,turret_error_deg\n"
                    );
                } catch (IOException e) {
                    lastSaveStatus = "Error creando CSV: " + e.getMessage();
                }
            }
        } else {
            lastSaveStatus = "Almacenamiento no disponible";
        }

        telemetry.addLine("BIOBUZZ CALIBRACION V4 (CLUSTERS)");
        telemetry.addLine("G1 A: Guardar CSV | G1 Y: Cambiar Cluster");
        telemetry.addLine("G1 Izq/Der: Rampa Abajo/Arriba");
        telemetry.addLine("G2 B: Torreta ON/OFF | G2 X: Auto-Interpolacion ON/OFF");
        telemetry.update();
    }

    // =========================================
    // START
    // =========================================

    @Override
    public void start() {
        vision.setCluster(ALL_CLUSTERS[clusterIndex]);
        vision.start();

        turret.clearFault();
        turret.enableHold();
        turret.setTarget(turret.getAngle());
        turretTracking = false;

        rampaCmd.subir();
    }

    // =========================================
    // LOOP
    // =========================================

    @Override
    public void loop() {

        // =====================================
        // DRIVE
        // =====================================

        driveCmd.execute();
        drive.update();

        double x = drive.getX();
        double y = drive.getY();
        double heading = drive.getHeadingDegrees();

        // =====================================
        // CAMBIO DE CLUSTER (G1 Y)
        // =====================================

        boolean clusterBtn = gamepad1.y;
        if (clusterBtn && !previousClusterSwitch) {
            clusterIndex = (clusterIndex + 1) % ALL_CLUSTERS.length;
            vision.setCluster(ALL_CLUSTERS[clusterIndex]);
            aim.resetVisionLock();
            gamepad1.rumble(0.4, 0.4, 100);
        }
        previousClusterSwitch = clusterBtn;

        vision.update();

        // =====================================
        // TURRET (G2 B = Tracking | Start = 0° | Back = Reset Lock)
        // =====================================

        boolean b = gamepad2.b;
        boolean home = gamepad2.start;
        boolean reset = gamepad2.back;

        if (reset && !previousBack) {
            turret.clearFault();
            aim.resetVisionLock();
        }

        if (home && !previousStart) {
            if (aim.isEnabled()) aim.disable();
            turretTracking = false;
            turret.clearFault();
            turret.enableHold();
            turret.setTarget(0.0);
        }

        if (b && !previousB) {
            if (turretTracking) {
                if (aim.isEnabled()) aim.disable();
                turretTracking = false;
                turret.clearFault();
                turret.enableHold();
                turret.setVelocityFeedforward(0);
                turret.setTarget(turret.getAngle());
            } else {
                turret.clearFault();
                aim.setMode(TurretAimClusterController.Mode.COMBINED);
                aim.resetVisionLock();
                aim.enable();
                turretTracking = aim.isEnabled();
            }
        }

        previousB = b;
        previousStart = home;
        previousBack = reset;

        if (turretTracking && !aim.isEnabled()) turretTracking = false;

        if (turretTracking) {
            aim.update();
        } else {
            turret.setVelocityFeedforward(0);
            turret.update();
        }

        // =====================================
        // RAMPA (G1 D-Pad Izq = Bajar / Der = Subir)
        // =====================================

        boolean rDown = gamepad1.dpad_left;
        boolean rUp = gamepad1.dpad_right;
        if (rDown && !previousRampaDown) rampaCmd.bajar();
        if (rUp && !previousRampaUp) rampaCmd.subir();
        previousRampaDown = rDown;
        previousRampaUp = rUp;
        rampaCmd.execute();

        // =====================================
        // INTAKE
        // =====================================

        intakeCmd.execute(
                gamepad2.y,
                gamepad2.right_bumper,
                gamepad2.a,
                gamepad2.left_bumper,
                gamepad1,
                gamepad2
        );

        // =====================================
        // TOGGLE MODO INTERPOLACION (G2 X)
        // =====================================

        boolean autoInterpBtn = gamepad2.x;
        if (autoInterpBtn && !previousAutoInterpBtn) {
            autoInterpEnabled = !autoInterpEnabled;
        }
        previousAutoInterpBtn = autoInterpBtn;

        // =====================================
        // SHOOTER Y HOOD (MANUAL VS AUTO-INTERP)
        // =====================================

        ShooterInterpolation.Result interpResult = ShooterInterpolation.calculate(x, y);

        if (autoInterpEnabled) {
            shooterCmd.execute(
                    gamepad1.x, 0, 0,
                    false, false, false, false,
                    false, false
            );

            if (interpResult != null && Double.isFinite(interpResult.tps)) {
                shooter.setTargetTPS(interpResult.tps);
                hood.setIndex(interpResult.hoodLevel - 1);
            }
            shooter.update();

        } else {
            shooterCmd.execute(
                    gamepad1.x,
                    gamepad2.right_trigger,
                    gamepad2.left_trigger,
                    false, false, false, false,
                    false, false
            );

            hoodCmd.execute(
                    gamepad2.dpad_up,
                    gamepad2.dpad_down,
                    gamepad2.dpad_left,
                    gamepad2.dpad_right
            );
        }

        // =====================================
        // DISTANCIA AL CENTRO DEL CLUSTER ACTIVO
        // =====================================

        double[] clusterCenter = vision.getCluster().getClusterCenter();
        double goalX = clusterCenter[0];
        double goalY = clusterCenter[1];

        double dx = goalX - x;
        double dy = goalY - y;
        double distanceCm = Math.hypot(dx, dy) * 2.54;

        TurretVisionV6.VisibleTag bestTag = vision.getBestVisibleTag();
        int activeTagId = (bestTag != null) ? bestTag.id : -1;
        double currentTx = (bestTag != null) ? bestTag.tx : 0.0;

        // =====================================
        // GUARDAR MUESTRA (G1 A)
        // =====================================

        boolean saveButton = gamepad1.a;

        if (saveButton && !previousSave) {
            saveSample(
                    x,
                    y,
                    heading,
                    goalX,
                    goalY,
                    distanceCm,
                    shooter.getTargetTPS(),
                    shooter.getActualTPS(),
                    hood.getPositionNumber(),
                    vision.getCluster().getShortName(),
                    activeTagId,
                    currentTx,
                    turret.getError()
            );
            gamepad1.rumble(0.7, 0.7, 120);
        }

        previousSave = saveButton;

        // =====================================
        // DRIVER STATION
        // =====================================

        telemetry.addLine("=== BIOBUZZ CALIBRACION V4 (CLUSTERS) ===");

        telemetry.addData("Modo Shooter",
                autoInterpEnabled ? "AUTO INTERPOLACION (X,Y)" : "MANUAL TUNING");

        telemetry.addData("Pedro X / Y", "%.2f / %.2f | H: %.1f°", x, y, heading);
        telemetry.addData("Distancia Cluster", "%.1f cm (%.1f in)", distanceCm, distanceCm / 2.54);

        if (interpResult != null) {
            telemetry.addData("Interp Sugerida",
                    "TPS: %.0f | Hood: %d (Dist vecino: %.1f in)",
                    interpResult.tps,
                    interpResult.hoodLevel,
                    interpResult.nearestDistance);
        }

        telemetry.addLine("===== TURRET & CLUSTERS =====");
        telemetry.addData("Cluster (G1 Y)", "%s | Tags (%d): %s",
                vision.getCluster().getShortName(),
                vision.getVisibleCount(),
                vision.getDetectedIdsSummary());
        telemetry.addData("Tracking (G2 B)", turretTracking ? "ACTIVO (" + aim.getStatus() + ")" : "FIJO");
        telemetry.addData("Turret Angle / Target", "%.2f° / %.2f°", turret.getAngle(), turret.getTarget());
        telemetry.addData("Turret Error", "%.2f°", turret.getError());
        telemetry.addData("Vision Offset", "%.2f° (Tx: %.2f°)", aim.getVisionOffset(), currentTx);

        telemetry.addLine("===== SHOOTER & HOOD =====");
        telemetry.addData("Shooter", shooter.isEnabled() ? "ON" : "OFF");
        telemetry.addData("TPS Actual / Target", "%.1f / %.1f", shooter.getActualTPS(), shooter.getTargetTPS());
        telemetry.addData("Hood", "%d / 5 (Servo: %.4f)", hood.getPositionNumber(), hood.getPosition());
        telemetry.addData("Rampa (G1 Izq/Der)", "%s", rampa.getStatus());

        telemetry.addLine("===== INTAKE =====");
        telemetry.addData("Auto Intake (G2 Y)", intake.isAutoIntakeEnabled());
        telemetry.addData("Distancia", "%.1f cm", intake.getBottomCm());
        telemetry.addData("Ball Count", "%d / 4", intake.getBallCount());
        telemetry.addData("Sensor V2 / V3", "%s / %s", intake.isBottomDetected(), intake.isTopDetected());

        telemetry.addLine("===== CALIBRACION =====");
        telemetry.addData("Muestras (G1 A)", "%d | %s", sampleCount, lastSaveStatus);
        telemetry.update();

        // =====================================
        // FTC DASHBOARD
        // =====================================

        TelemetryPacket packet = new TelemetryPacket(false);
        drawBioBuzzField(packet);

        packet.put("Modo Interp", autoInterpEnabled);
        packet.put("Cluster", vision.getCluster().getShortName());
        packet.put("Pedro X", x);
        packet.put("Pedro Y", y);
        packet.put("Heading", heading);
        packet.put("Distancia calculada cm", distanceCm);
        packet.put("Tags Visibles", vision.getVisibleCount());
        packet.put("Best Tag ID", activeTagId);
        packet.put("Tracking", turretTracking);
        packet.put("Turret Error", turret.getError());
        packet.put("Vision Offset", aim.getVisionOffset());
        packet.put("Camera Tx", currentTx);
        packet.put("Shooter Target TPS", shooter.getTargetTPS());
        packet.put("Shooter Actual TPS", shooter.getActualTPS());
        packet.put("Hood Position", hood.getPositionNumber());
        packet.put("Ball Count", intake.getBallCount());
        packet.put("Muestras", sampleCount);
        packet.put("Ultimo guardado", lastSaveStatus);

        double dashX = x - FIELD_HALF;
        double dashY = y - FIELD_HALF;
        double goalDashX = goalX - FIELD_HALF;
        double goalDashY = goalY - FIELD_HALF;
        double headingRad = Math.toRadians(heading);

        Canvas c = packet.fieldOverlay();
        c.setStroke("#EAB308").setStrokeWidth(2).strokeLine(dashX, dashY, goalDashX, goalDashY);
        c.setFill("#16A34A").fillCircle(goalDashX, goalDashY, 4);
        c.setStroke("#2563EB").setStrokeWidth(3).strokeCircle(dashX, dashY, 9);
        c.setStroke("#2563EB").setStrokeWidth(3)
                .strokeLine(dashX, dashY, dashX + 14 * Math.cos(headingRad), dashY + 14 * Math.sin(headingRad));

        dashboard.sendTelemetryPacket(packet);
    }

    private void drawBioBuzzField(TelemetryPacket packet) {
        Canvas c = packet.fieldOverlay();

        c.setFill("#292929").fillRect(-72, -72, 144, 144);
        c.setStroke("#555555").setStrokeWidth(1);
        for (int i = -72; i <= 72; i += 24) {
            c.strokeLine(i, -72, i, 72);
            c.strokeLine(-72, i, 72, i);
        }
        c.setStroke("#B0B0B0").setStrokeWidth(1).strokeRect(-72, -72, 144, 144);

        c.setStroke("#EF3340").setStrokeWidth(2).strokeRect(-72, 24, 10, 24);
        c.setStroke("#315BEA").setStrokeWidth(2).strokeRect(62, -48, 10, 24);

        c.setFill("#474747").fillRect(-25, -22, 50, 44);
        c.setStroke("#171717").setStrokeWidth(2).strokeRect(-25, -22, 50, 44);
        c.setFill("#F5C76E").fillRect(-12, -4, 24, 8);

        c.setStroke("#F02C3B").setStrokeWidth(2);
        c.strokeRect(-24, 8, 20, 10);
        c.strokeLine(-24, 18, -14, 23);
        c.strokeLine(-14, 23, -4, 18);

        c.strokeRect(-24, -18, 20, 10);
        c.strokeLine(-24, -8, -14, -3);
        c.strokeLine(-14, -3, -4, -8);

        c.setStroke("#3457E5").setStrokeWidth(2);
        c.strokeRect(4, 8, 20, 10);
        c.strokeLine(4, 8, 14, 3);
        c.strokeLine(14, 3, 24, 8);

        c.strokeRect(4, -18, 20, 10);
        c.strokeLine(4, -18, 14, -23);
        c.strokeLine(14, -23, 24, -18);

        c.setFill("#F6BC4B");
        c.fillCircle(-72, -24, 2.3);
        c.fillCircle(72, 24, 2.3);
        c.fillCircle(-24, 72, 2.3);
        c.fillCircle(24, -72, 2.3);

        c.setFill("#4ADE80");
        double[][] calibratedPoints = {
                {12, 12}, {24, 12}, {36, 12},
                {12, 24}, {24, 24}, {36, 24},
                {12, 36}, {24, 36}, {36, 36},
                {60, 28}, {60, 25}, {60, 15},
                {57, 10}, {54, 4}
        };
        for (double[] pt : calibratedPoints) {
            c.fillCircle(pt[0] - FIELD_HALF, pt[1] - FIELD_HALF, 1.5);
        }
    }

    private void saveSample(
            double x,
            double y,
            double heading,
            double goalX,
            double goalY,
            double distanceCm,
            double targetTPS,
            double actualTPS,
            int hoodPosition,
            String clusterName,
            int tagId,
            double tx,
            double turretError) {

        if (csvFile == null) {
            lastSaveStatus = "CSV no disponible";
            return;
        }

        String line = String.format(
                Locale.US,
                "%d,%.3f,%.3f,%.3f,"
                        + "%.3f,%.3f,%.2f,"
                        + "%.1f,%.1f,%d,"
                        + "%s,%d,%.3f,%.3f\n",
                sampleCount + 1,
                x,
                y,
                heading,
                goalX,
                goalY,
                distanceCm,
                targetTPS,
                actualTPS,
                hoodPosition,
                clusterName,
                tagId,
                tx,
                turretError
        );

        try (FileWriter writer = new FileWriter(csvFile, true)) {
            writer.write(line);
            sampleCount++;
            lastSaveStatus = "Muestra " + sampleCount + " guardada";
        } catch (IOException e) {
            lastSaveStatus = "Error CSV: " + e.getMessage();
        }
    }

    @Override
    public void stop() {
        if (shooterCmd != null) shooterCmd.stop();
        if (intakeCmd != null) intakeCmd.stop();
        if (rampaCmd != null) rampaCmd.stop();
        if (aim != null) aim.disable();
        if (vision != null) vision.stop();
        if (turret != null) {
            turret.setVelocityFeedforward(0);
            turret.disable();
        }
        if (driveCmd != null) driveCmd.stop();
    }
}
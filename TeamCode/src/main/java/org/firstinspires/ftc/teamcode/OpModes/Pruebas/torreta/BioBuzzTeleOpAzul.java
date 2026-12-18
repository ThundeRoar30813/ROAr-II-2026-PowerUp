package org.firstinspires.ftc.teamcode.OpModes.Pruebas.torreta;


import com.qualcomm.robotcore.eventloop.opmode.Disabled;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.*;
import org.firstinspires.ftc.teamcode.Commands.drive.MecanumDriveCmd;
import org.firstinspires.ftc.teamcode.Commands.intake.IntakeCommand;
import org.firstinspires.ftc.teamcode.Commands.rampa.RampaCommand;
import org.firstinspires.ftc.teamcode.Commands.turret.TurretVisionV5;
import org.firstinspires.ftc.teamcode.Commands.turret.TurretAimControllerV77;

@Disabled
@TeleOp(name = "BIOBUZZ TELEOP - AZUL", group = "Competencia")
public class BioBuzzTeleOpAzul extends OpMode {

    public static double START_X = 95.0;
    public static double START_Y = 135.0;
    public static double START_HEADING = 90.0;

    public static double FIELD_SIZE = 144.0;
    public static double FIELD_MID_Y = 72.0;
    private static final double FIELD_HALF = 72.0;

    // Coordenadas exactas Pedro Pathing - Alianza Azul
    public static double TAG39_X = 82.97, TAG39_Y = 56.54; // Abajo Izquierda
    public static double TAG40_X = 87.37, TAG40_Y = 55.39; // Abajo Derecha
    public static double TAG44_X = 81.43, TAG44_Y = 82.57; // Arriba Izquierda
    public static double TAG43_X = 87.56, TAG43_Y = 82.76; // Arriba Derecha

    public static double BLUE_SPLIT_X_BOTTOM = 85.2;
    public static double BLUE_SPLIT_X_TOP = 84.5;
    public static double ZONE_HYSTERESIS = 2.0;

    public static double IDLE_TPS = 600.0;
    public static double RT_THRESHOLD = 0.20;
    public static double HOOD_HYSTERESIS = 0.15;
    public static double MAX_TABLE_DISTANCE_IN = 144.0;

    private DriveSubsystem drive;
    private MecanumDriveCmd driveCmd;
    private TurretSubsystemV4 turret;
    private TurretVisionV5 vision;
    private TurretAimControllerV77 aim;
    private IntakeSubsystem intake;
    private IntakeCommand intakeCmd;
    private ShooterSubsystem shooter;
    private HoodSubsystem hood;
    private RampaSubsystem rampa;
    private RampaCommand rampaCmd;
    private FtcDashboard dashboard;

    private boolean isUpperHalf = true;
    private boolean isRightSide = true;
    private int selectedTag = 43;
    private String poseSource = "DEFAULT";
    private String relocStatus = "LISTO";

    private boolean tracking = false;
    private boolean previousB = false;
    private boolean previousStart = false;
    private boolean previousBack = false;
    private boolean previousUp = false;
    private boolean previousDown = false;
    private boolean previousLeft = false;
    private boolean previousRight = false;
    private boolean previousRelocalize = false;

    private int hoodLevel = 3;
    private double globalTPSOffset = 0.0;
    private double requestedTPS = IDLE_TPS;

    private double tableX = Double.NaN;
    private double tableY = Double.NaN;
    private boolean validTable = false;
    private ShooterInterpolation.Result interpolation;

    @Override
    public void init() {
        drive = new DriveSubsystem(hardwareMap);

        // Si viene de Autonomo (incluso si se corto por tiempo o choque), hereda su ultima pose real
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

        turret = new TurretSubsystemV4(hardwareMap);
        vision = new TurretVisionV5(hardwareMap);
        aim = new TurretAimControllerV77(drive, turret, vision);
        aim.setMode(TurretAimControllerV77.Mode.COMBINED);

        // Selecciona cuadrante y Tag segun la pose inicial (Auto o Default)
        isUpperHalf = (initY > FIELD_MID_Y);
        double splitX = isUpperHalf ? BLUE_SPLIT_X_TOP : BLUE_SPLIT_X_BOTTOM;
        isRightSide = (initX > splitX);
        selectedTag = !isUpperHalf ? (isRightSide ? 40 : 39) : (isRightSide ? 43 : 44);
        vision.setSelectedTag(selectedTag);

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

        dashboard = FtcDashboard.getInstance();

        telemetry.addLine("BIOBUZZ TELEOP AZUL LISTO [" + poseSource + "]");
        telemetry.addData("Pose Inicial", "X: %.1f | Y: %.1f | H: %.1f° | Tag: %d",
                initX, initY, initH, selectedTag);
        telemetry.addLine("G2 B: Activar/Pausar Torreta | G1 D-Pad Abajo: Reubicar con Tag");
        telemetry.update();
    }

    @Override
    public void start() {
        vision.setSelectedTag(selectedTag);
        vision.start();

        rampaCmd.subir();

        shooter.setTargetTPS(IDLE_TPS);
        shooter.setEnabled(true);

        // Arranca con la torreta centrada en 0° (Home) para evitar saltos; presiona G2 B para activar rastreo
        turret.clearFault();
        turret.enableHold();
        turret.setTarget(0.0);
        tracking = false;
    }

    private double[] getActiveTagCoords(int tagId) {
        switch (tagId) {
            case 39: return new double[]{TAG39_X, TAG39_Y};
            case 40: return new double[]{TAG40_X, TAG40_Y};
            case 44: return new double[]{TAG44_X, TAG44_Y};
            case 43:
            default: return new double[]{TAG43_X, TAG43_Y};
        }
    }

    private void updateZoneAndTag() {
        double x = drive.getX();
        double y = drive.getY();
        if (!Double.isFinite(x) || !Double.isFinite(y)) return;

        if (isUpperHalf) {
            if (y < FIELD_MID_Y - ZONE_HYSTERESIS) isUpperHalf = false;
        } else {
            if (y > FIELD_MID_Y + ZONE_HYSTERESIS) isUpperHalf = true;
        }

        double splitX = isUpperHalf ? BLUE_SPLIT_X_TOP : BLUE_SPLIT_X_BOTTOM;
        if (isRightSide) {
            if (x < splitX - ZONE_HYSTERESIS) isRightSide = false;
        } else {
            if (x > splitX + ZONE_HYSTERESIS) isRightSide = true;
        }

        int nextTag;
        if (!isUpperHalf) {
            nextTag = isRightSide ? 40 : 39;
        } else {
            nextTag = isRightSide ? 43 : 44;
        }

        if (nextTag != selectedTag) {
            selectedTag = nextTag;
            vision.setSelectedTag(selectedTag);
            aim.resetVisionLock();
        }
    }

    private void checkOdometryRelocalize() {
        boolean relocBtn = gamepad1.dpad_down;
        if (relocBtn && !previousRelocalize) {
            if (vision.hasTarget()) {
                double distM = vision.getDistanceToTagMeters();
                if (Double.isFinite(distM) && distM > 0.2 && distM < 4.5) {
                    double distIn = distM * 39.3700787;
                    double[] tagCoords = getActiveTagCoords(selectedTag);

                    double heading = drive.getHeadingDegrees();
                    double turretAngle = turret.getAngle();
                    double tx = vision.getTx();

                    double angleToTagDeg = heading + (TurretAimControllerV77.TURRET_DIRECTION_SIGN * turretAngle)
                            + (TurretAimControllerV77.TX_SIGN * tx);
                    double rad = Math.toRadians(angleToTagDeg);

                    double correctedX = tagCoords[0] - distIn * Math.cos(rad);
                    double correctedY = tagCoords[1] - distIn * Math.sin(rad);

                    // Proteccion anti-salto: solo corrige si cae en cancha y a <= 30 in de su pose actual
                    double jumpDist = Math.hypot(correctedX - drive.getX(), correctedY - drive.getY());
                    if (correctedX >= 0.0 && correctedX <= FIELD_SIZE
                            && correctedY >= 0.0 && correctedY <= FIELD_SIZE
                            && jumpDist <= 30.0) {
                        drive.setInitialPose(correctedX, correctedY, heading);
                        aim.resetVisionLock();
                        poseSource = "REUBICADO (TAG " + selectedTag + ")";
                        relocStatus = String.format("OK -> (%.1f, %.1f)", correctedX, correctedY);
                        gamepad1.rumble(0.8, 0.8, 150);
                    } else {
                        relocStatus = String.format("RECHAZADO (SALTO %.0f in)", jumpDist);
                    }
                } else {
                    relocStatus = "DISTANCIA INVALIDA";
                }
            } else {
                relocStatus = "SIN TAG VISIBLE";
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

        if (downRamp && !previousLeft) {
            rampaCmd.bajar();
        }
        if (upRamp && !previousRight) {
            rampaCmd.subir();
        }

        previousLeft = downRamp;
        previousRight = upRamp;

        rampaCmd.execute();
    }

    private void updateInterpolation() {
        double x = drive.getX();
        double y = drive.getY();

        validTable = false;
        interpolation = null;

        if (!Double.isFinite(x) || !Double.isFinite(y)) return;

        tableX = FIELD_SIZE - x;
        tableY = isUpperHalf ? (FIELD_SIZE - y) : y;

        interpolation = ShooterInterpolation.calculate(tableX, tableY);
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
            turret.clearFault();
            aim.resetVisionLock();
        }

        if (home && !previousStart) {
            if (aim.isEnabled()) aim.disable();
            tracking = false;
            turret.clearFault();
            turret.enableHold();
            turret.setTarget(0.0);
        }

        if (b && !previousB) {
            if (tracking) {
                aim.disable();
                tracking = false;
                turret.enableHold();
                turret.setTarget(turret.getAngle());
            } else {
                turret.clearFault();
                aim.resetVisionLock();
                aim.enable();
                tracking = aim.isEnabled();
            }
        }

        previousB = b;
        previousStart = home;
        previousBack = reset;

        if (tracking && !aim.isEnabled()) tracking = false;

        if (tracking) {
            aim.update();
        } else {
            turret.setVelocityFeedforward(0);
            turret.update();
        }
    }

    @Override
    public void loop() {
        driveCmd.execute();
        drive.update();

        updateTPSAdjustment();
        updateRampaControls();
        updateZoneAndTag();
        vision.update();
        checkOdometryRelocalize();
        updateTurretControls();

        intakeCmd.execute(
                gamepad2.y,
                gamepad2.right_bumper,
                gamepad2.a,
                gamepad2.left_bumper,
                gamepad1,
                gamepad2
        );

        updateInterpolation();

        boolean shooting = gamepad2.right_trigger > RT_THRESHOLD;
        if (shooting && validTable && interpolation != null) {
            requestedTPS = interpolation.tps + globalTPSOffset;
        } else {
            requestedTPS = IDLE_TPS;
        }

        shooter.setTargetTPS(Math.max(0.0, requestedTPS));
        shooter.setEnabled(true);
        shooter.update();

        telemetry.addLine("=== BIOBUZZ TELEOP AZUL ===");
        telemetry.addData("Pose [" + poseSource + "]", "X: %.1f | Y: %.1f | H: %.1f°",
                drive.getX(), drive.getY(), drive.getHeadingDegrees());
        telemetry.addData("Reubicar (G1 DPad Abajo)", relocStatus);
        telemetry.addData("Zona", "%s - %s",
                isUpperHalf ? "ARRIBA" : "ABAJO",
                isRightSide ? "DERECHA" : "IZQUIERDA");
        telemetry.addData("Torreta (G2 B)", tracking ? "ACTIVA (" + aim.getStatus() + ")" : "PAUSADA / HOLD");
        telemetry.addData("Tag Activo", "%d (Visible: %s | Tx: %.1f°)",
                selectedTag, vision.hasTarget(), vision.getTx());
        telemetry.addData("Turret Error", "%.2f° (Offset Vis: %.1f°)",
                turret.getError(), aim.getVisionOffset());
        telemetry.addData("Shooter TPS", "%.0f / %.0f (Offset %+.0f)",
                shooter.getActualTPS(), shooter.getTargetTPS(), globalTPSOffset);
        telemetry.addData("Hood Level", "%d / 5", hoodLevel);
        telemetry.addData("Rampa", "%s (Ticks: %d)", rampa.getStatus(), rampa.getTicks());
        telemetry.addData("Pelotas", intake.getBallCount());
        telemetry.update();

        sendDashboardPacket(shooting);
    }

    private void sendDashboardPacket(boolean shooting) {
        TelemetryPacket packet = new TelemetryPacket(false);
        Canvas c = packet.fieldOverlay();

        c.setFill("#292929").fillRect(-72, -72, 144, 144);
        c.setStroke("#555555").setStrokeWidth(1);
        for (int i = -72; i <= 72; i += 24) {
            c.strokeLine(i, -72, i, 72);
            c.strokeLine(-72, i, 72, i);
        }
        c.setStroke("#315BEA").setStrokeWidth(2).strokeRect(-72, -72, 144, 144);

        double[] tagCoords = getActiveTagCoords(selectedTag);
        double gx = tagCoords[0];
        double gy = tagCoords[1];

        double rx = drive.getX() - FIELD_HALF;
        double ry = drive.getY() - FIELD_HALF;
        double hRad = drive.getHeadingRadians();

        c.setStroke("#EAB308").setStrokeWidth(2).strokeLine(rx, ry, gx - FIELD_HALF, gy - FIELD_HALF);
        c.setFill("#315BEA").fillCircle(gx - FIELD_HALF, gy - FIELD_HALF, 4);
        c.setStroke("#22C55E").setStrokeWidth(3).strokeCircle(rx, ry, 9);
        c.setStroke("#22C55E").setStrokeWidth(3).strokeLine(rx, ry, rx + 14 * Math.cos(hRad), ry + 14 * Math.sin(hRad));

        packet.put("Alianza", "AZUL");
        packet.put("Pose Source", poseSource);
        packet.put("Torreta Activa", tracking);
        packet.put("Tag Activo", selectedTag);
        packet.put("TPS Target", shooter.getTargetTPS());
        packet.put("TPS Real", shooter.getActualTPS());
        packet.put("Rampa", rampa.getStatus());
        dashboard.sendTelemetryPacket(packet);
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.stop();
        if (intakeCmd != null) intakeCmd.stop();
        if (rampaCmd != null) rampaCmd.stop();
        if (aim != null) aim.disable();
        if (vision != null) vision.stop();
        if (turret != null) { turret.setVelocityFeedforward(0); turret.disable(); }
        if (driveCmd != null) driveCmd.stop();
    }
}
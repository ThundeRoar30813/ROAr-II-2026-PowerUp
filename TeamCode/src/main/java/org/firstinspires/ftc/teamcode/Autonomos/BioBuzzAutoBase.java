package org.firstinspires.ftc.teamcode.Autonomos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Commands.rampa.RampaCommand;
import org.firstinspires.ftc.teamcode.Commands.turret.TurretAimControllerV77;
import org.firstinspires.ftc.teamcode.Commands.turret.TurretVisionV5;
import org.firstinspires.ftc.teamcode.Subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.HoodSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.PoseStorage;
import org.firstinspires.ftc.teamcode.Subsystems.RampaSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterInterpolation;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.TurretSubsystemV4;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;

public abstract class BioBuzzAutoBase extends OpMode {

    // =========================================
    // AJUSTES GENERALES
    // =========================================
    public static double FALLBACK_SHOOTER_TPS = 1200.0;
    public static double SHOOTER_TOLERANCE = 60.0;
    public static double AIM_TOLERANCE = 2.5;

    public static double READY_STABLE_S = 0.08;
    public static double SHOOT_WAIT_MAX_S = 2.0;

    public static double PATH_TIMEOUT_S = 7.0;
    public static double PATH_POSITION_TOLERANCE = 10.0;

    public static double FIELD_SIZE = 144.0;
    public static double FIELD_MID_Y = 72.0;
    public static double HOOD_HYSTERESIS = 0.15;
    public static double MAX_TABLE_DISTANCE_IN = 36.0;

    // Divisiones X centradas con coordenadas reales Pedro Pathing
    public static double RED_SPLIT_X_BOTTOM = 57.9;
    public static double RED_SPLIT_X_TOP = 57.6;
    public static double BLUE_SPLIT_X_BOTTOM = 85.2;
    public static double BLUE_SPLIT_X_TOP = 84.5;
    public static double TAG_HYSTERESIS = 2.0;

    // =========================================
    // SUBSYSTEMS
    // =========================================
    protected Follower follower;
    protected DriveSubsystem drive;
    protected TurretSubsystemV4 turret;
    protected TurretVisionV5 vision;
    protected TurretAimControllerV77 aim;
    protected ShooterSubsystem shooter;
    protected HoodSubsystem hood;
    protected IntakeSubsystem intake;
    protected RampaSubsystem rampa;
    protected RampaCommand rampaCmd;

    protected final PoseFactory pf = PoseFactory.degrees();

    // =========================================
    // ESTADO DEL SECUENCIADOR
    // =========================================
    private interface AutoStep {
        void start();
        boolean isFinished();
        String getName();
    }

    private final List<AutoStep> steps = new ArrayList<>();
    private int currentStepIndex = -1;
    private boolean finishedAll = false;
    private boolean faulted = false;
    private String faultReason = "NONE";
    private String lastWarning = "OK";

    private boolean isBlueAlliance = false;
    private boolean useShooter = true;
    private boolean useTurret = true;
    private boolean useRamp = true;

    private Pose startPose;
    private Pose lastWaypoint;

    private boolean feeding = false;
    private boolean collecting = false;

    private int selectedTag = 36;
    private boolean isUpperHalf = false;
    private boolean isRightSide = false;

    private int hoodLevel = 3;
    private boolean validTable = false;
    private double autoOffsetTPS = 0.0;
    private ShooterInterpolation.Result interpolation;

    // =========================================
    // CONFIGURACION DE RECETA (PARA HIJOS)
    // =========================================
    protected abstract void buildRoutine();

    protected void configure(boolean isBlue, boolean enableTurret, boolean enableShooter, boolean enableRamp) {
        this.isBlueAlliance = isBlue;
        this.useTurret = enableTurret;
        this.useShooter = enableShooter;
        this.useRamp = enableRamp;
    }

    protected void setAutoTPSOffset(double offset) {
        this.autoOffsetTPS = offset;
    }

    protected Pose pose(double xRed, double yRed, double headingRed) {
        if (!isBlueAlliance) {
            return pf.of(xRed, yRed, headingRed);
        }
        double xBlue = FIELD_SIZE - xRed;
        double headingBlue = wrap180(180.0 - headingRed);
        return pf.of(xBlue, yRed, headingBlue);
    }

    protected void setStart(double xRed, double yRed, double headingRed) {
        this.startPose = pose(xRed, yRed, headingRed);
        this.lastWaypoint = this.startPose;
    }

    // --- BLOQUES RAPIDOS DE ACCION ---

    protected void lineTo(double xRed, double yRed, double headingRed, String label) {
        final Pose from = lastWaypoint;
        final Pose to = pose(xRed, yRed, headingRed);
        final Path path = Paths.line(from, to).constant(to);
        lastWaypoint = to;
        addPathStep(path, to, label, false);
    }

    protected void curveTo(double c1x, double c1y, double xRed, double yRed, double headingRed, String label) {
        final Pose from = lastWaypoint;
        final Pose c1 = pose(c1x, c1y, 0);
        final Pose to = pose(xRed, yRed, headingRed);
        final Path path = Paths.curve(from, c1, to).linear(from, to);
        lastWaypoint = to;
        addPathStep(path, to, label, true);
    }

    protected void curveTo(double c1x, double c1y, double c2x, double c2y, double xRed, double yRed, double headingRed, String label) {
        final Pose from = lastWaypoint;
        final Pose c1 = pose(c1x, c1y, 0);
        final Pose c2 = pose(c2x, c2y, 0);
        final Pose to = pose(xRed, yRed, headingRed);
        final Path path = Paths.curve(from, c1, c2, to).linear(from, to);
        lastWaypoint = to;
        addPathStep(path, to, label, true);
    }

    protected void relocalizeTurretOnly(final String label) {
        steps.add(new AutoStep() {
            @Override
            public void start() {
                if (useTurret && aim != null) {
                    aim.resetVisionLock();
                }
            }
            @Override public boolean isFinished() { return true; }
            @Override public String getName() { return label; }
        });
    }

    protected void shoot(final double feedSeconds, final String label) {
        steps.add(new AutoStep() {
            long startNs;
            long readyNs = 0;
            boolean isFeeding = false;

            @Override
            public void start() {
                startNs = System.nanoTime();
                readyNs = 0;
                isFeeding = false;
                feeding = false;
            }

            @Override
            public boolean isFinished() {
                double elapsed = (System.nanoTime() - startNs) * 1e-9;

                if (!isFeeding) {
                    if (isReadyToShoot()) {
                        if (readyNs == 0) readyNs = System.nanoTime();
                        if ((System.nanoTime() - readyNs) * 1e-9 >= READY_STABLE_S) {
                            isFeeding = true;
                            feeding = true;
                            startNs = System.nanoTime();
                        }
                    } else {
                        readyNs = 0;
                        if (elapsed > SHOOT_WAIT_MAX_S) {
                            isFeeding = true;
                            feeding = true;
                            startNs = System.nanoTime();
                        }
                    }
                    return false;
                } else {
                    if ((System.nanoTime() - startNs) * 1e-9 >= feedSeconds) {
                        feeding = false;
                        return true;
                    }
                    return false;
                }
            }

            @Override
            public String getName() {
                return label + (isFeeding ? " [DISPARANDO]" : " [APUNTANDO]");
            }
        });
    }

    protected void startCollectAndRampDown() {
        steps.add(new AutoStep() {
            @Override
            public void start() {
                collecting = true;
                if (!intake.isAutoIntakeEnabled()) intake.toggleAutoIntake();
                if (useRamp) rampaCmd.bajar();
            }
            @Override public boolean isFinished() { return true; }
            @Override public String getName() { return "BAJAR RAMPA + INTAKE ON"; }
        });
    }

    protected void stopCollectAndRampUp() {
        steps.add(new AutoStep() {
            @Override
            public void start() {
                collecting = false;
                if (intake.isAutoIntakeEnabled()) intake.toggleAutoIntake();
                if (useRamp) rampaCmd.subir();
            }
            @Override public boolean isFinished() { return true; }
            @Override public String getName() { return "SUBIR RAMPA + INTAKE OFF"; }
        });
    }

    protected void waitSeconds(final double seconds, final String label) {
        steps.add(new AutoStep() {
            long startNs;
            @Override public void start() { startNs = System.nanoTime(); }
            @Override public boolean isFinished() { return (System.nanoTime() - startNs) * 1e-9 >= seconds; }
            @Override public String getName() { return label; }
        });
    }

    private void addPathStep(final Path path, final Pose goal, final String label, final boolean isCurve) {
        steps.add(new AutoStep() {
            long startNs;
            boolean observedBusy = false;

            @Override
            public void start() {
                startNs = System.nanoTime();
                observedBusy = false;
                schedule(follow(follower, path));
            }

            @Override
            public boolean isFinished() {
                double elapsed = (System.nanoTime() - startNs) * 1e-9;

                if (follower.isBusy()) {
                    observedBusy = true;
                    // Si una trayectoria se atora contra pared/pelota por mas de PATH_TIMEOUT_S, avanza al siguiente paso sin matar el auto
                    if (elapsed > PATH_TIMEOUT_S) {
                        lastWarning = "TIMEOUT_SKIP: " + label;
                        Scheduler.reset();
                        follower.manual(0, 0, 0);
                        return true;
                    }
                    return false;
                }

                Pose actual = follower.pose();
                double dist = Math.hypot(actual.x() - goal.x(), actual.y() - goal.y());

                // Si el camino era muy corto y el follower ya esta sobre el destino tras 0.25s, no se queda congelado
                if (!observedBusy) {
                    if (elapsed > 0.25 && dist <= 3.0) {
                        return true;
                    }
                    if (elapsed > 1.5) {
                        lastWarning = "NO_BUSY_SKIP: " + label;
                        return true;
                    }
                    return false;
                }

                if (dist > PATH_POSITION_TOLERANCE) {
                    lastWarning = "DESVIO (" + String.format("%.1f", dist) + " in): " + label;
                }

                if (isCurve && useTurret && aim != null && aim.isEnabled()) {
                    aim.resetVisionLock();
                }

                return true;
            }

            @Override
            public String getName() {
                return label;
            }
        });
    }

    // =========================================
    // CICLO DE VIDA OPMODE
    // =========================================
    @Override
    public void init() {
        Scheduler.reset();
        PoseStorage.clear();
        steps.clear();
        currentStepIndex = -1;
        finishedAll = false;
        faulted = false;
        faultReason = "NONE";
        lastWarning = "OK";

        buildRoutine();

        if (startPose == null) {
            startPose = pose(44.5916, 9.0788, 90);
        }

        follower = Constants.create(hardwareMap);
        drive = new DriveSubsystem(follower);
        drive.setPose(startPose);

        turret = new TurretSubsystemV4(hardwareMap);
        vision = new TurretVisionV5(hardwareMap);
        aim = new TurretAimControllerV77(drive, turret, vision);
        aim.setMode(TurretAimControllerV77.Mode.COMBINED);
        turret.maxPower = 1.0;

        shooter = new ShooterSubsystem(hardwareMap);
        shooter.setTargetTPS(FALLBACK_SHOOTER_TPS);
        shooter.setEnabled(false);

        hood = new HoodSubsystem(hardwareMap);
        hoodLevel = 3;
        hood.setIndex(hoodLevel - 1);

        intake = new IntakeSubsystem(hardwareMap);
        rampa = new RampaSubsystem(hardwareMap);
        rampaCmd = new RampaCommand(rampa);

        telemetry.addLine("AUTO LISTO | Alianza: " + (isBlueAlliance ? "AZUL" : "ROJO"));
        telemetry.addData("Pasos cargados", steps.size());
        telemetry.update();
    }

    @Override
    public void start() {
        isUpperHalf = (startPose.y() > FIELD_MID_Y);
        double splitX = !isBlueAlliance
                ? (isUpperHalf ? RED_SPLIT_X_TOP : RED_SPLIT_X_BOTTOM)
                : (isUpperHalf ? BLUE_SPLIT_X_TOP : BLUE_SPLIT_X_BOTTOM);
        isRightSide = (startPose.x() > splitX);

        if (!isBlueAlliance) {
            selectedTag = !isUpperHalf ? (isRightSide ? 35 : 36) : (isRightSide ? 32 : 31);
        } else {
            selectedTag = !isUpperHalf ? (isRightSide ? 40 : 39) : (isRightSide ? 43 : 44);
        }
        vision.setSelectedTag(selectedTag);

        updateShooterTableAndHood();

        if (useTurret) {
            vision.start();
            aim.enable();
        }
        if (useShooter) {
            double initialTPS = (validTable && interpolation != null)
                    ? (interpolation.tps + autoOffsetTPS)
                    : FALLBACK_SHOOTER_TPS;
            shooter.setTargetTPS(Math.max(0.0, initialTPS));
            shooter.setEnabled(true);
        }
        if (useRamp) {
            rampaCmd.subir();
        }

        advanceStep();
    }

    private void advanceStep() {
        currentStepIndex++;
        if (currentStepIndex < steps.size()) {
            steps.get(currentStepIndex).start();
        } else {
            finishedAll = true;
        }
    }

    @Override
    public void loop() {
        drive.update();
        Scheduler.execute();

        // Guarda la pose real de Pedro Pathing en todo momento para el TeleOp
        PoseStorage.savePose(drive.getX(), drive.getY(), drive.getHeadingDegrees());

        updateZoneAndSelectedTag();
        updateShooterTableAndHood();

        if (useTurret) {
            vision.update();

            // Si la torreta llega a un limite mecanico en una curva, limpia la falla y sigue en vez de cancelar el auto
            if (turret.isFault()) {
                lastWarning = "TURRET_LIMIT_AUTO_CLEAR";
                turret.clearFault();
            }

            if (finishedAll) {
                if (aim.isEnabled()) aim.disable();
                turret.enableHold();
                turret.setVelocityFeedforward(0);
                turret.setTarget(0.0);
                turret.update();
            } else if (!faulted) {
                if (!aim.isEnabled()) aim.enable();
                aim.update();
            }
        }

        if (useShooter) {
            double targetTPS = (validTable && interpolation != null)
                    ? (interpolation.tps + autoOffsetTPS)
                    : FALLBACK_SHOOTER_TPS;
            shooter.setTargetTPS(Math.max(0.0, targetTPS));
            shooter.update();
        }

        if (useRamp) rampaCmd.execute();
        intake.update(false, false, feeding, false);

        if (finishedAll) {
            feeding = false;
            shooter.setEnabled(false);
            intake.stop();
        } else if (currentStepIndex >= 0 && currentStepIndex < steps.size()) {
            if (steps.get(currentStepIndex).isFinished()) {
                advanceStep();
            }
        }

        String stepLabel = finishedAll
                ? "COMPLETADO (TORRETA EN 0°)"
                : steps.get(currentStepIndex).getName();

        telemetry.addData("Alianza", isBlueAlliance ? "AZUL" : "ROJO");
        telemetry.addData("Paso", "%d / %d -> %s",
                Math.min(currentStepIndex + 1, steps.size()), steps.size(), stepLabel);
        telemetry.addData("Aviso", lastWarning);
        telemetry.addData("Pose Pedro", "X: %.1f | Y: %.1f | H: %.1f°",
                drive.getX(), drive.getY(), drive.getHeadingDegrees());
        telemetry.addData("Zona / Tag", "%s-%s | Tag %d (Vis: %s | Tx: %.1f°)",
                isUpperHalf ? "ARR" : "ABJ", isRightSide ? "DER" : "IZQ",
                selectedTag, vision.hasTarget(), vision.getTx());
        telemetry.addData("Turret Angulo", "%.1f° (Offset: %.2f°)",
                turret.getAngle(), aim.getVisionOffset());
        telemetry.addData("Shooter TPS", "%.0f / %.0f [%s] | Hood: %d/5",
                shooter.getActualTPS(), shooter.getTargetTPS(),
                validTable ? "TABLA" : "FALLBACK", hoodLevel);
        telemetry.addData("Ramp Ticks", rampa.getTicks());
        telemetry.update();
    }

    private void updateZoneAndSelectedTag() {
        double x = drive.getX();
        double y = drive.getY();
        if (!Double.isFinite(x) || !Double.isFinite(y)) return;

        if (isUpperHalf) {
            if (y < FIELD_MID_Y - TAG_HYSTERESIS) isUpperHalf = false;
        } else {
            if (y > FIELD_MID_Y + TAG_HYSTERESIS) isUpperHalf = true;
        }

        double splitX;
        if (!isBlueAlliance) {
            splitX = isUpperHalf ? RED_SPLIT_X_TOP : RED_SPLIT_X_BOTTOM;
        } else {
            splitX = isUpperHalf ? BLUE_SPLIT_X_TOP : BLUE_SPLIT_X_BOTTOM;
        }

        if (isRightSide) {
            if (x < splitX - TAG_HYSTERESIS) isRightSide = false;
        } else {
            if (x > splitX + TAG_HYSTERESIS) isRightSide = true;
        }

        int nextTag;
        if (!isBlueAlliance) {
            if (!isUpperHalf) {
                nextTag = isRightSide ? 35 : 36;
            } else {
                nextTag = isRightSide ? 32 : 31;
            }
        } else {
            if (!isUpperHalf) {
                nextTag = isRightSide ? 40 : 39;
            } else {
                nextTag = isRightSide ? 43 : 44;
            }
        }

        if (nextTag != selectedTag) {
            selectedTag = nextTag;
            vision.setSelectedTag(selectedTag);
            if (aim != null) aim.resetVisionLock();
        }
    }

    private void updateShooterTableAndHood() {
        double x = drive.getX();
        double y = drive.getY();

        validTable = false;
        interpolation = null;

        if (!Double.isFinite(x) || !Double.isFinite(y)) return;

        // Simetria en espejo para los 4 cuadrantes (Rojo/Azul y Arriba/Abajo)
        double tableX = isBlueAlliance ? (FIELD_SIZE - x) : x;
        double tableY = isUpperHalf ? (FIELD_SIZE - y) : y;

        interpolation = ShooterInterpolation.calculate(tableX, tableY);
        if (interpolation == null) return;

        validTable = Double.isFinite(interpolation.tps)
                && Double.isFinite(interpolation.nearestDistance)
                && interpolation.nearestDistance <= MAX_TABLE_DISTANCE_IN;

        if (validTable && useShooter) {
            updateHood(interpolation.hoodInterpolated);
        }
    }

    private void updateHood(double level) {
        if (!Double.isFinite(level) || hood == null) return;
        int nextLevel = hoodLevel;
        while (nextLevel < 5 && level > nextLevel + 0.5 + HOOD_HYSTERESIS) nextLevel++;
        while (nextLevel > 1 && level < nextLevel - 0.5 - HOOD_HYSTERESIS) nextLevel--;
        if (nextLevel != hoodLevel) {
            hoodLevel = nextLevel;
            hood.setIndex(hoodLevel - 1);
        }
    }

    private boolean isReadyToShoot() {
        boolean shooterOk = !useShooter || Math.abs(shooter.getActualTPS() - shooter.getTargetTPS()) <= SHOOTER_TOLERANCE;
        boolean turretOk = !useTurret || (turret.isReadyToShoot(AIM_TOLERANCE) && !turret.isFault() && aim.isEnabled());
        boolean rampOk = !useRamp || rampa.isReady();
        return shooterOk && turretOk && rampOk;
    }

    private double wrap180(double a) {
        a %= 360.0;
        if (a > 180.0) a -= 360.0;
        if (a < -180.0) a += 360.0;
        return a;
    }

    @Override
    public void stop() {
        if (drive != null) {
            PoseStorage.savePose(drive.getX(), drive.getY(), drive.getHeadingDegrees());
        }
        feeding = false;
        if (intake != null) intake.stop();
        if (shooter != null) shooter.stop();
        if (aim != null) aim.disable();
        if (turret != null) turret.stop();
        if (vision != null) vision.stop();
        if (rampaCmd != null) rampaCmd.stop();
        Scheduler.reset();
        if (drive != null) drive.stop();
    }
}
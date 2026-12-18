package org.firstinspires.ftc.teamcode.Autonomos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Commands.rampa.RampaCommand;
import org.firstinspires.ftc.teamcode.Commands.turret.AprilTagCluster;
import org.firstinspires.ftc.teamcode.Commands.turret.TurretAimClusterController;
import org.firstinspires.ftc.teamcode.Commands.turret.TurretVisionSwyft;
import org.firstinspires.ftc.teamcode.Subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.GobildaLedSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.HoodSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.PoseStorage;
import org.firstinspires.ftc.teamcode.Subsystems.RampaSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterTableAzul;
import org.firstinspires.ftc.teamcode.Subsystems.TurretSubsystemV4;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;

public abstract class BioBuzzAutoAzulV2 extends OpMode {

    public static double FALLBACK_SHOOTER_TPS = 735.0;
    public static double SHOOTER_TOLERANCE = 50.0;
    public static double AIM_TOLERANCE = 3.0;

    public static double READY_STABLE_S = 0.06;
    public static double FIRST_SHOT_WAIT_MAX_S = 7.95;
    public static double FIRST_SHOT_MIN_CHARGE_S = 0.75;
    public static double SHOOT_WAIT_MAX_S = 0.65;

    public static double PATH_TIMEOUT_S = 3.5;
    public static double STALL_TIMEOUT_S = 0.75;
    public static double STALL_SPEED_THRESHOLD_IN_S = 1.1;
    public static double PATH_POSITION_TOLERANCE = 10.0;
    public static double AUTO_TOTAL_TIMEOUT_S = 28.0;

    public static double FIELD_MID_Y = 72.0;
    public static double CLUSTER_HYSTERESIS = 2.0;
    public static double HOOD_HYSTERESIS = 0.15;
    public static double MAX_TABLE_DISTANCE_IN = 144.0;

    protected Follower follower;
    protected DriveSubsystem drive;
    protected TurretSubsystemV4 turret;
    protected TurretVisionSwyft vision;
    protected TurretAimClusterController aim;
    protected ShooterSubsystem shooter;
    protected HoodSubsystem hood;
    protected IntakeSubsystem intake;
    protected RampaSubsystem rampa;
    protected RampaCommand rampaCmd;
    protected GobildaLedSubsystem leds;

    private List<LynxModule> allHubs = new ArrayList<>();
    private double loopHz = 0.0;
    private long lastLoopNs = 0;

    protected final PoseFactory pf = PoseFactory.degrees();

    private interface AutoStep {
        void start();
        boolean isFinished();
        String getName();
    }

    private final List<AutoStep> steps = new ArrayList<>();
    private int currentStepIndex = -1;
    private boolean finishedAll = false;
    private boolean forcedTimeReset = false;
    private boolean emergencyParkingActive = false;
    private String lastWarning = "OK";
    private long autoStartNs = 0;
    private boolean firstShotDone = false;

    private boolean useShooter = true;
    private boolean useTurret = true;
    private boolean useRamp = true;

    private Pose startPose;
    private Pose parkPose;
    private Pose lastWaypoint;

    private boolean feeding = false;
    private boolean collecting = false;

    private int lastBallCount = 0;
    private long redFlashUntilMs = 0L;

    private boolean hasLookaheadPose = false;
    private double lookaheadX = 0.0;
    private double lookaheadY = 0.0;

    private boolean isUpperHalf = true;
    private AprilTagCluster.ClusterType activeClusterType = AprilTagCluster.ClusterType.BLUE_SCORING_TOP;

    private int hoodLevel = 3;
    private boolean validTable = false;
    private double autoOffsetTPS = 0.0;
    private double tempTurretOffsetDeg = 0.0;
    private boolean manualTurretAngleActive = false;
    private double manualTurretAngleDeg = 0.0;
    private ShooterTableAzul.Result interpolation;

    protected abstract void buildRoutine();

    protected void configure(boolean enableTurret, boolean enableShooter, boolean enableRamp) {
        this.useTurret = enableTurret;
        this.useShooter = enableShooter;
        this.useRamp = enableRamp;
    }

    protected void setAutoTPSOffset(double offset) {
        this.autoOffsetTPS = offset;
    }

    protected Pose pose(double x, double y, double heading) {
        return pf.of(x, y, heading);
    }

    protected void setStart(double x, double y, double heading) {
        this.startPose = pose(x, y, heading);
        this.lastWaypoint = this.startPose;
    }

    protected void setPark(double x, double y, double heading) {
        this.parkPose = pose(x, y, heading);
    }

    /**
     * Aplica un offset temporal (en grados) sobre el objetivo Azul sin borrar los de Dashboard.
     * Llama setTurretOffset(0.0) para volver al normal.
     */
    protected void setTurretOffset(final double offsetDeg) {
        steps.add(new AutoStep() {
            @Override
            public void start() {
                manualTurretAngleActive = false;
                tempTurretOffsetDeg = offsetDeg;
                TurretAimClusterController.EXTRA_ROUTINE_OFFSET_DEG = offsetDeg;
            }

            @Override
            public boolean isFinished() {
                return true;
            }

            @Override
            public String getName() {
                return String.format("OFFSET TORRETA AZUL: %+.1f°", offsetDeg);
            }
        });
    }

    /**
     * Mueve la torreta a un angulo exacto fijo (en grados) durante la rutina.
     */
    protected void setTurretManualAngle(final double angleDeg) {
        steps.add(new AutoStep() {
            @Override
            public void start() {
                manualTurretAngleActive = true;
                manualTurretAngleDeg = angleDeg;
            }

            @Override
            public boolean isFinished() {
                return true;
            }

            @Override
            public String getName() {
                return String.format("ANGULO MANUAL TORRETA: %.1f°", angleDeg);
            }
        });
    }

    /**
     * Devuelve el control automatico de la torreta hacia los puntos Azules.
     */
    protected void clearTurretManualAngle() {
        steps.add(new AutoStep() {
            @Override
            public void start() {
                manualTurretAngleActive = false;
            }

            @Override
            public boolean isFinished() {
                return true;
            }

            @Override
            public String getName() {
                return "TORRETA AUTO AZUL";
            }
        });
    }

    private void resetTempTurretState() {
        tempTurretOffsetDeg = 0.0;
        manualTurretAngleActive = false;
        manualTurretAngleDeg = 0.0;
        TurretAimClusterController.EXTRA_ROUTINE_OFFSET_DEG = 0.0;
    }

    protected void lineTo(double x, double y, double heading, String label) {
        final Pose from = lastWaypoint;
        final Pose to = pose(x, y, heading);
        final Path path = Paths.line(from, to).constant(to);
        lastWaypoint = to;
        addPathStep(path, to, label, false, false, -1.0);
    }

    protected void lineToLinearHeading(double x, double y, double heading, String label) {
        final Pose from = lastWaypoint;
        final Pose to = pose(x, y, heading);
        final Path path = Paths.line(from, to).linear(from, to);
        lastWaypoint = to;
        addPathStep(path, to, label, false, false, -1.0);
    }

    protected void lineToAndPrepShoot(double x, double y, double heading, String label) {
        final Pose from = lastWaypoint;
        final Pose to = pose(x, y, heading);
        final Path path = Paths.line(from, to).constant(to);
        lastWaypoint = to;
        addPathStep(path, to, label, false, true, -1.0);
    }

    protected void lineToLinearHeadingAndPrepShoot(double x, double y, double heading, String label) {
        final Pose from = lastWaypoint;
        final Pose to = pose(x, y, heading);
        final Path path = Paths.line(from, to).linear(from, to);
        lastWaypoint = to;
        addPathStep(path, to, label, false, true, -1.0);
    }

    protected void lineToAndPrepCollect(double x, double y, double heading, double triggerDistIn, String label) {
        final Pose from = lastWaypoint;
        final Pose to = pose(x, y, heading);
        final Path path = Paths.line(from, to).constant(to);
        lastWaypoint = to;
        addPathStep(path, to, label, false, false, triggerDistIn);
    }

    protected void curveTo(double c1x, double c1y, double x, double y, double heading, String label) {
        final Pose from = lastWaypoint;
        final Pose c1 = pose(c1x, c1y, 0);
        final Pose to = pose(x, y, heading);
        final Path path = Paths.curve(from, c1, to).linear(from, to);
        lastWaypoint = to;
        addPathStep(path, to, label, true, false, -1.0);
    }

    protected void curveTo(double c1x, double c1y, double c2x, double c2y, double x, double y, double heading, String label) {
        final Pose from = lastWaypoint;
        final Pose c1 = pose(c1x, c1y, 0);
        final Pose c2 = pose(c2x, c2y, 0);
        final Pose to = pose(x, y, heading);
        final Path path = Paths.curve(from, c1, c2, to).linear(from, to);
        lastWaypoint = to;
        addPathStep(path, to, label, true, false, -1.0);
    }

    protected void relocalizeTurretCluster(final String label) {
        steps.add(new AutoStep() {
            long startNs;

            @Override
            public void start() {
                startNs = System.nanoTime();
                if (useTurret && aim != null && !manualTurretAngleActive) {
                    updateZoneAndCluster();
                    turret.clearFault();
                    turret.enableHold();
                    aim.setMode(TurretAimClusterController.Mode.PEDRO_ONLY);
                    if (!aim.isEnabled()) {
                        aim.enable();
                    }
                }
            }

            @Override
            public boolean isFinished() {
                if (!useTurret || aim == null) return true;
                double elapsed = (System.nanoTime() - startNs) * 1e-9;
                return (elapsed >= 0.12 && turret.isReadyToShoot(AIM_TOLERANCE)) || elapsed >= 0.85;
            }

            @Override
            public String getName() {
                return label;
            }
        });
    }

    protected void shoot(final double feedSeconds, final String label) {
        steps.add(new AutoStep() {
            long startNs;
            long readyNs = 0;
            boolean isFeeding = false;
            boolean isFirstShot = false;

            @Override
            public void start() {
                hasLookaheadPose = false;
                startNs = System.nanoTime();
                readyNs = 0;
                isFeeding = false;
                feeding = false;
                isFirstShot = !firstShotDone;
                firstShotDone = true;

                if (useTurret && aim != null && !manualTurretAngleActive) {
                    updateZoneAndCluster();
                    turret.clearFault();
                    turret.enableHold();
                    aim.setMode(TurretAimClusterController.Mode.PEDRO_ONLY);
                    if (!aim.isEnabled()) aim.enable();
                }
            }

            @Override
            public boolean isFinished() {
                double elapsed = (System.nanoTime() - startNs) * 1e-9;
                double maxWait = isFirstShot ? FIRST_SHOT_WAIT_MAX_S : SHOOT_WAIT_MAX_S;
                double minCharge = isFirstShot ? FIRST_SHOT_MIN_CHARGE_S : 0.0;

                if (!isFeeding) {
                    if (elapsed >= minCharge && isReadyToShoot()) {
                        if (readyNs == 0) readyNs = System.nanoTime();
                        if ((System.nanoTime() - readyNs) * 1e-9 >= READY_STABLE_S) {
                            isFeeding = true;
                            feeding = true;
                            startNs = System.nanoTime();
                        }
                    } else {
                        readyNs = 0;
                        if (elapsed > maxWait) {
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
                return label + (isFeeding ? " [DISPARANDO]" : " [APUNTANDO_AZUL]");
            }
        });
    }

    protected void collectUntilFull(final double maxSeconds, final String label) {
        steps.add(new AutoStep() {
            long startNs;

            @Override
            public void start() {
                startNs = System.nanoTime();
                collecting = true;
                if (!intake.isAutoIntakeEnabled()) intake.toggleAutoIntake();
                if (useRamp) rampaCmd.bajar();
            }

            @Override
            public boolean isFinished() {
                double elapsed = (System.nanoTime() - startNs) * 1e-9;
                if (intake != null && intake.getBallCount() >= 3 && elapsed >= 0.25) {
                    return true;
                }
                return elapsed >= maxSeconds;
            }

            @Override
            public String getName() {
                return label + " [" + (intake != null ? intake.getBallCount() : 0) + "/3]";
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

    private void addPathStep(
            final Path path,
            final Pose goal,
            final String label,
            final boolean isCurve,
            final boolean prepShootAtGoal,
            final double prepCollectDistIn) {

        steps.add(new AutoStep() {
            long startNs;
            long stallStartNs = 0;
            boolean observedBusy = false;
            boolean triggeredCollect = false;

            @Override
            public void start() {
                startNs = System.nanoTime();
                stallStartNs = 0;
                observedBusy = false;
                triggeredCollect = false;

                if (prepShootAtGoal) {
                    hasLookaheadPose = true;
                    lookaheadX = goal.x();
                    lookaheadY = goal.y();
                } else {
                    hasLookaheadPose = false;
                }

                schedule(follow(follower, path));
            }

            @Override
            public boolean isFinished() {
                double elapsed = (System.nanoTime() - startNs) * 1e-9;
                Pose actual = follower.pose();
                double dist = Math.hypot(actual.x() - goal.x(), actual.y() - goal.y());

                if (prepCollectDistIn > 0.0 && !triggeredCollect && dist <= prepCollectDistIn) {
                    triggeredCollect = true;
                    collecting = true;
                    if (!intake.isAutoIntakeEnabled()) intake.toggleAutoIntake();
                    if (useRamp) rampaCmd.bajar();
                }

                if (follower.isBusy()) {
                    observedBusy = true;

                    if (elapsed > PATH_TIMEOUT_S) {
                        lastWarning = "TIMEOUT_SKIP: " + label;
                        hasLookaheadPose = false;
                        Scheduler.reset();
                        follower.manual(0, 0, 0);
                        return true;
                    }

                    if (elapsed > 0.45 && dist > 2.5 && drive.getLinearSpeed() < STALL_SPEED_THRESHOLD_IN_S) {
                        if (stallStartNs == 0) {
                            stallStartNs = System.nanoTime();
                        } else if ((System.nanoTime() - stallStartNs) * 1e-9 >= STALL_TIMEOUT_S) {
                            lastWarning = "STALL_SKIP (" + String.format("%.1f", dist) + " in): " + label;
                            hasLookaheadPose = false;
                            Scheduler.reset();
                            follower.manual(0, 0, 0);
                            return true;
                        }
                    } else {
                        stallStartNs = 0;
                    }

                    return false;
                }

                if (!observedBusy) {
                    if (elapsed > 0.25 && dist <= 3.0) {
                        hasLookaheadPose = false;
                        return true;
                    }
                    if (elapsed > 1.2) {
                        lastWarning = "NO_BUSY_SKIP: " + label;
                        hasLookaheadPose = false;
                        return true;
                    }
                    return false;
                }

                if (dist > PATH_POSITION_TOLERANCE) {
                    lastWarning = "DESVIO (" + String.format("%.1f", dist) + " in): " + label;
                }

                hasLookaheadPose = false;
                return true;
            }

            @Override
            public String getName() {
                return label;
            }
        });
    }

    @Override
    public void init() {
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        Scheduler.reset();
        PoseStorage.clear();
        steps.clear();
        currentStepIndex = -1;
        finishedAll = false;
        forcedTimeReset = false;
        emergencyParkingActive = false;
        firstShotDone = false;
        hasLookaheadPose = false;
        parkPose = null;
        lastWarning = "OK";
        resetTempTurretState();

        buildRoutine();

        if (startPose == null) {
            startPose = pose(99.4084, 134.9212, -90.0);
        }
        if (parkPose == null && lastWaypoint != null) {
            parkPose = lastWaypoint;
        }

        follower = Constants.create(hardwareMap);
        drive = new DriveSubsystem(follower);
        drive.setPose(startPose);

        turret = new TurretSubsystemV4(hardwareMap);
        turret.maxPower = 1.0;
        turret.disable();

        vision = new TurretVisionSwyft(hardwareMap);
        aim = new TurretAimClusterController(drive, turret, vision);
        aim.setMode(TurretAimClusterController.Mode.PEDRO_ONLY);

        isUpperHalf = (startPose.y() > FIELD_MID_Y);
        activeClusterType = isUpperHalf
                ? AprilTagCluster.ClusterType.BLUE_SCORING_TOP
                : AprilTagCluster.ClusterType.BLUE_AUDIENCE_BOTTOM;
        vision.setCluster(activeClusterType);

        shooter = new ShooterSubsystem(hardwareMap);
        shooter.setTargetTPS(FALLBACK_SHOOTER_TPS);
        shooter.setEnabled(false);

        hood = new HoodSubsystem(hardwareMap);
        hoodLevel = 3;

        intake = new IntakeSubsystem(hardwareMap);
        rampa = new RampaSubsystem(hardwareMap);
        rampaCmd = new RampaCommand(rampa);

        leds = new GobildaLedSubsystem(hardwareMap);
        leds.setRainbow();

        telemetry.addLine("AUTO AZUL V2 LISTO (100% ODOMETRIA PEDRO)");
        telemetry.addData("Pose Inicial", "X: %.1f | Y: %.1f | H: %.1f°",
                startPose.x(), startPose.y(), startPose.heading());
        telemetry.addData("Objetivo Inicial", vision.getCluster().getShortName());
        if (parkPose != null) {
            telemetry.addData("Park Detectado", "X: %.1f | Y: %.1f | H: %.1f°",
                    parkPose.x(), parkPose.y(), parkPose.heading());
        }
        telemetry.addData("Pasos cargados", steps.size());
        telemetry.update();
    }

    @Override
    public void init_loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        drive.update();
        if (leds != null) {
            leds.update();
        }
    }

    @Override
    public void start() {
        autoStartNs = System.nanoTime();
        lastLoopNs = autoStartNs;
        forcedTimeReset = false;
        emergencyParkingActive = false;
        firstShotDone = false;
        resetTempTurretState();

        isUpperHalf = (startPose.y() > FIELD_MID_Y);
        activeClusterType = isUpperHalf
                ? AprilTagCluster.ClusterType.BLUE_SCORING_TOP
                : AprilTagCluster.ClusterType.BLUE_AUDIENCE_BOTTOM;

        vision.setCluster(activeClusterType);

        if (hood != null) {
            hood.setIndex(hoodLevel - 1);
        }
        updateShooterTableAndHood();

        if (useTurret) {
            turret.clearFault();
            turret.enableHold();
            aim.setMode(TurretAimClusterController.Mode.PEDRO_ONLY);
            if (!aim.isEnabled()) aim.enable();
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

        lastBallCount = intake != null ? intake.getBallCount() : 0;
        redFlashUntilMs = 0L;

        advanceStep();
    }

    private void advanceStep() {
        currentStepIndex++;
        if (currentStepIndex < steps.size()) {
            steps.get(currentStepIndex).start();
        } else {
            finishedAll = true;
            resetTempTurretState();
        }
    }

    private void triggerEmergencyEndPark(double autoElapsedS) {
        finishedAll = true;
        forcedTimeReset = true;
        feeding = false;
        collecting = false;
        hasLookaheadPose = false;
        resetTempTurretState();

        Scheduler.reset();
        if (intake != null) intake.stop();
        if (shooter != null) shooter.setEnabled(false);
        if (useRamp && rampaCmd != null) rampaCmd.subir();

        if (parkPose != null && follower != null) {
            Pose current = follower.pose();
            double distToPark = Math.hypot(current.x() - parkPose.x(), current.y() - parkPose.y());
            if (distToPark > 2.5) {
                emergencyParkingActive = true;
                lastWarning = String.format("2S FINALES (%.1fs) -> PARKEANDO + RESET", autoElapsedS);
                Path parkPath = Paths.line(current, parkPose).linear(current, parkPose);
                schedule(follow(follower, parkPath));
                return;
            }
        }

        emergencyParkingActive = false;
        lastWarning = String.format("TIEMPO LIMITE (%.1fs) -> TORRETA A 0°", autoElapsedS);
        if (follower != null) follower.manual(0, 0, 0);
    }

    private void updateAutoLeds() {
        if (leds == null) return;

        int ballCount = intake != null ? intake.getBallCount() : 0;
        long nowMs = System.currentTimeMillis();

        if (ballCount > lastBallCount) {
            redFlashUntilMs = nowMs + 350L;
        }
        lastBallCount = ballCount;

        if (finishedAll) {
            leds.setSolid(GobildaLedSubsystem.LedColor.GREEN);
        } else if (feeding) {
            leds.setSolid(GobildaLedSubsystem.LedColor.BLUE);
        } else if (nowMs < redFlashUntilMs) {
            leds.setBlink(GobildaLedSubsystem.LedColor.RED);
        } else if (ballCount >= 4) {
            leds.setSolid(GobildaLedSubsystem.LedColor.GREEN);
        }

        leds.update();
    }

    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        long nowNs = System.nanoTime();
        double dtLoop = (nowNs - lastLoopNs) * 1e-9;
        lastLoopNs = nowNs;
        if (dtLoop > 0.0005) {
            loopHz = 0.9 * loopHz + 0.1 * (1.0 / dtLoop);
        }

        double autoElapsedS = (nowNs - autoStartNs) * 1e-9;

        if (!finishedAll && autoElapsedS >= AUTO_TOTAL_TIMEOUT_S) {
            triggerEmergencyEndPark(autoElapsedS);
        }

        drive.update();

        if (!finishedAll || emergencyParkingActive) {
            Scheduler.execute();
        }

        if (emergencyParkingActive && follower != null) {
            Pose actual = follower.pose();
            double distPark = (parkPose != null)
                    ? Math.hypot(actual.x() - parkPose.x(), actual.y() - parkPose.y())
                    : 0.0;
            if (!follower.isBusy() || distPark <= 2.5) {
                emergencyParkingActive = false;
                Scheduler.reset();
                follower.manual(0, 0, 0);
            }
        }

        PoseStorage.savePose(drive.getX(), drive.getY(), drive.getHeadingDegrees());

        updateZoneAndCluster();
        updateShooterTableAndHood();

        if (useTurret) {
            if (turret.isFault()) {
                lastWarning = "TURRET_LIMIT_AUTO_CLEAR";
                turret.clearFault();
                turret.enableHold();
            }

            if (finishedAll) {
                resetTempTurretState();
                if (aim.isEnabled()) aim.disable();
                turret.enableHold();
                turret.setVelocityFeedforward(0);
                turret.setTarget(0.0);
                turret.update();
            } else if (manualTurretAngleActive) {
                if (aim.isEnabled()) aim.disable();
                turret.enableHold();
                turret.setVelocityFeedforward(0);
                turret.setTarget(manualTurretAngleDeg);
                turret.update();
            } else {
                TurretAimClusterController.EXTRA_ROUTINE_OFFSET_DEG = tempTurretOffsetDeg;
                if (!turret.isEnabled()) turret.enableHold();
                if (!aim.isEnabled()) aim.enable();
                aim.update();
            }
        }

        if (useShooter && !finishedAll) {
            double targetTPS = (validTable && interpolation != null)
                    ? (interpolation.tps + autoOffsetTPS)
                    : FALLBACK_SHOOTER_TPS;
            shooter.setTargetTPS(Math.max(0.0, targetTPS));
            shooter.update();
        }

        if (useRamp) rampaCmd.execute();

        if (finishedAll) {
            feeding = false;
            shooter.setEnabled(false);
            intake.stop();
        } else {
            intake.update(false, false, feeding, false);
            if (currentStepIndex >= 0 && currentStepIndex < steps.size()) {
                if (steps.get(currentStepIndex).isFinished()) {
                    advanceStep();
                }
            }
        }

        updateAutoLeds();

        String stepLabel;
        if (emergencyParkingActive) {
            stepLabel = "PARKEANDO + RAMPA ARRIBA + TORRETA 0°";
        } else if (forcedTimeReset) {
            stepLabel = "REINICIO TORRETA 0° Y RAMPA (FIN TIEMPO)";
        } else if (finishedAll) {
            stepLabel = "COMPLETADO (TORRETA EN 0°)";
        } else {
            stepLabel = steps.get(currentStepIndex).getName();
        }

        telemetry.addData("AZUL V2 [ODOM] | Tiempo", "%.1f / 30.0 s (%.0f Hz)", autoElapsedS, loopHz);
        telemetry.addData("Paso", "%d / %d -> %s",
                Math.min(currentStepIndex + 1, steps.size()), steps.size(), stepLabel);
        telemetry.addData("Aviso", lastWarning);
        telemetry.addData("Pose Pedro", "X: %.1f | Y: %.1f | H: %.1f°",
                drive.getX(), drive.getY(), drive.getHeadingDegrees());
        telemetry.addData("Objetivo Azul", "%s (Off: %+.1f°)",
                vision.getCluster().getShortName(), tempTurretOffsetDeg);
        telemetry.addData("Turret Angulo", "%.1f° -> Target: %.1f° [%s]",
                turret.getAngle(), turret.getTarget(),
                manualTurretAngleActive ? "MANUAL" : aim.getStatus());
        telemetry.addData("Shooter TPS", "%.0f / %.0f [%s] | Hood: %d/5",
                shooter.getActualTPS(), shooter.getTargetTPS(),
                validTable ? (hasLookaheadPose ? "PRE-SPIN" : "TABLA_AZUL") : "FALLBACK", hoodLevel);
        telemetry.update();
    }

    private void updateZoneAndCluster() {
        double y = hasLookaheadPose ? lookaheadY : drive.getY();
        if (!Double.isFinite(y)) return;

        if (isUpperHalf) {
            if (y < FIELD_MID_Y - CLUSTER_HYSTERESIS) isUpperHalf = false;
        } else {
            if (y > FIELD_MID_Y + CLUSTER_HYSTERESIS) isUpperHalf = true;
        }

        AprilTagCluster.ClusterType nextCluster = isUpperHalf
                ? AprilTagCluster.ClusterType.BLUE_SCORING_TOP
                : AprilTagCluster.ClusterType.BLUE_AUDIENCE_BOTTOM;

        if (nextCluster != activeClusterType) {
            activeClusterType = nextCluster;
            vision.setCluster(activeClusterType);
        }
    }

    private void updateShooterTableAndHood() {
        double x = hasLookaheadPose ? lookaheadX : drive.getX();
        double y = hasLookaheadPose ? lookaheadY : drive.getY();

        validTable = false;
        interpolation = null;

        if (!Double.isFinite(x) || !Double.isFinite(y)) return;

        interpolation = ShooterTableAzul.calculate(x, y);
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
        boolean turretOk = !useTurret || (turret.isReadyToShoot(AIM_TOLERANCE) && !turret.isFault() && (aim.isEnabled() || manualTurretAngleActive));
        boolean rampOk = !useRamp || rampa.isReady();
        return shooterOk && turretOk && rampOk;
    }

    @Override
    public void stop() {
        resetTempTurretState();
        if (leds != null) {
            leds.stop();
        }
        if (drive != null) {
            PoseStorage.savePose(drive.getX(), drive.getY(), drive.getHeadingDegrees());
        }
        feeding = false;
        if (intake != null) intake.stop();
        if (shooter != null) shooter.stop();
        if (aim != null) aim.disable();
        if (turret != null) {
            turret.enableHold();
            turret.setVelocityFeedforward(0);
            turret.setTarget(0.0);
            turret.update();
            turret.stop();
        }
        if (vision != null) vision.stop();
        if (rampaCmd != null) rampaCmd.stop();
        Scheduler.reset();
        if (drive != null) drive.stop();
    }
}
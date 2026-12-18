package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDeviceSynch;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchDevice;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.ArrayList;
import java.util.List;

@Config
public class IntakeSubsystem {

    // =========================================
    // HARDWARE
    // =========================================

    private final DcMotorEx intake;
    private final DcMotorEx indexer;
    private final Servo gate;

    private final ColorSensor colorSensorV3;
    private final DistanceSensor distSensorV3;

    // =========================================
    // POTENCIAS DIRECTAS (SIN PIDF -> AHORRA BATERIA)
    // =========================================

    public static double INTAKE_LOAD_POWER = 0.90;
    public static double INDEXER_LOAD_POWER = 0.40;
    public static double INDEXER_THIRD_PUSH_POWER = 0.65;

    public static double INTAKE_FEED_POWER = 0.90;
    public static double INDEXER_FEED_POWER = 0.72;

    // Potencias para reversa (desatascar / escupir pelotas)
    public static double INTAKE_REVERSE_POWER = -0.85;
    public static double INDEXER_REVERSE_POWER = -0.70;

    public static boolean USE_PULSED_FEED = false;

    public static double FEED_ON_SEC = 0.14;
    public static double FEED_PAUSE_SEC = 0.04;

    // =========================================
    // UMBRALES DEL SENSOR V3 (SOLO DISTANCIA IR) Y TIEMPOS
    // =========================================

    public static double GATE_CLOSED = 40.0 / 180.0;
    public static double GATE_OPEN = 90.0 / 180.0;

    public static double V3_DIST_ENTER_CM = 1.90;
    public static double V3_DIST_EXIT_CM = 1.94;

    public static int MAX_BALLS = 4;
    public static int BALLS_TO_STOP_INDEXER = 3;

    public static double GATE_OPEN_DELAY_SEC = 0.09;
    public static double THIRD_BALL_RISE_DELAY_SEC = 0.65;

    public static double POST_FEED_HOLD_SEC = 0.42;

    public static long DEBOUNCE_NS = 30_000_000L;

    // =========================================
    // LISTA REAL DE PELOTAS Y ESTADOS
    // =========================================

    private final List<String> ballList = new ArrayList<>();

    private boolean autoIntakeEnabled = false;
    private boolean gateOpen = false;

    private boolean ballDetected = false;
    private boolean previousBallDetected = false;

    private boolean newBottomBallTrigger = false;
    private boolean wasFeeding = false;

    private long lastCountTime = 0;
    private long thirdBallDetectedNs = 0;
    private long feedStartNs = 0;
    private long feedReleaseNs = 0;

    // Telemetria
    private double sensorCm = 999;
    private double targetIntakePower = 0;
    private double targetIndexerPower = 0;

    // =========================================
    // CONSTRUCTOR
    // =========================================

    public IntakeSubsystem(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, "intake1");
        indexer = hardwareMap.get(DcMotorEx.class, "intake2");

        intake.setDirection(DcMotor.Direction.REVERSE);
        indexer.setDirection(DcMotor.Direction.FORWARD);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        indexer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        indexer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setPower(0.0);
        indexer.setPower(0.0);

        gate = hardwareMap.tryGet(Servo.class, "gate");
        if (gate != null) {
            gate.setDirection(Servo.Direction.REVERSE);
        }
        setGate(false);

        colorSensorV3 = hardwareMap.tryGet(ColorSensor.class, "colorV3");
        boostSensorPolling(colorSensorV3);
        distSensorV3 = colorSensorV3 instanceof DistanceSensor ? (DistanceSensor) colorSensorV3 : null;
    }

    private void boostSensorPolling(ColorSensor sensor) {
        if (sensor instanceof I2cDeviceSynchDevice) {
            Object client = ((I2cDeviceSynchDevice<?>) sensor).getDeviceClient();
            if (client instanceof I2cDeviceSynch) {
                ((I2cDeviceSynch) client).setReadWindow(
                        new I2cDeviceSynch.ReadWindow(0x04, 24, I2cDeviceSynch.ReadMode.REPEAT)
                );
            }
        }
    }

    // =========================================
    // ACTUALIZAR SENSOR V3 Y LISTA
    // =========================================

    private void updateSensors(boolean feeding) {
        long now = System.nanoTime();

        sensorCm = (distSensorV3 != null) ? distSensorV3.getDistance(DistanceUnit.CM) : 999.0;

        if (distSensorV3 == null) {
            ballDetected = false;
        } else if (!ballDetected) {
            ballDetected = (sensorCm < V3_DIST_ENTER_CM);
        } else if (sensorCm >= V3_DIST_EXIT_CM) {
            ballDetected = false;
        }

        if (!feeding && ballList.size() < MAX_BALLS) {
            boolean risingEdge = ballDetected && !previousBallDetected
                    && (now - lastCountTime > DEBOUNCE_NS);

            double sinceThirdSec = (thirdBallDetectedNs != 0)
                    ? (now - thirdBallDetectedNs) / 1_000_000_000.0
                    : 0.0;
            boolean fourthArrivedPegada = (ballList.size() == BALLS_TO_STOP_INDEXER)
                    && ballDetected
                    && (sinceThirdSec >= THIRD_BALL_RISE_DELAY_SEC);

            if (risingEdge || fourthArrivedPegada) {
                lastCountTime = now;
                ballList.add("Pelota " + (ballList.size() + 1));
                newBottomBallTrigger = true;

                if (ballList.size() == BALLS_TO_STOP_INDEXER) {
                    thirdBallDetectedNs = now;
                }
            }
        }

        previousBallDetected = ballDetected;
    }

    // =========================================
    // LOGICA DE INDEXER EN CARGA
    // =========================================

    private double getLoadingIndexerPower() {
        long now = System.nanoTime();
        int count = ballList.size();

        if (count < BALLS_TO_STOP_INDEXER) {
            return INDEXER_LOAD_POWER;
        }

        if (count == BALLS_TO_STOP_INDEXER && thirdBallDetectedNs != 0) {
            double elapsed3 = (now - thirdBallDetectedNs) / 1_000_000_000.0;
            return (elapsed3 < THIRD_BALL_RISE_DELAY_SEC) ? INDEXER_THIRD_PUSH_POWER : 0.0;
        }

        return 0.0;
    }

    private void resetLoadTimers() {
        thirdBallDetectedNs = 0;
    }

    // =========================================
    // CONTROL PRINCIPAL (SOBRECARGA COMPATIBLE)
    // =========================================

    public void update(
            boolean autoToggle,
            boolean manualIntake,
            boolean feed,
            boolean resetCount) {
        update(autoToggle, manualIntake, feed, resetCount, false);
    }

    public void update(
            boolean autoToggle,
            boolean manualIntake,
            boolean feed,
            boolean resetCount,
            boolean reverse) {

        long now = System.nanoTime();

        if (manualIntake || autoIntakeEnabled || reverse) {
            feedReleaseNs = 0;
        }

        if (feed) {
            feedReleaseNs = 0;
        } else if (wasFeeding && feedReleaseNs == 0) {
            feedReleaseNs = now;
        }

        boolean inPostFeedHold = (feedReleaseNs != 0)
                && ((now - feedReleaseNs) / 1_000_000_000.0 < POST_FEED_HOLD_SEC);
        boolean effectiveFeed = feed || inPostFeedHold;

        updateSensors(effectiveFeed || reverse);

        targetIntakePower = 0.0;
        targetIndexerPower = 0.0;

        // PRIORIDAD 0: REVERSA (BOTON LIBRE DRIVER 2 - X)
        if (reverse) {
            autoIntakeEnabled = false;
            wasFeeding = false;
            feedReleaseNs = 0;
            ballList.clear();
            resetLoadTimers();

            setGate(false);
            targetIntakePower = INTAKE_REVERSE_POWER;
            targetIndexerPower = INDEXER_REVERSE_POWER;
        }
        // PRIORIDAD 1: ALIMENTAR PARA DISPARAR (INCLUYE EMPUJE EXTRA DE 0.42s AL SOLTAR)
        else if (effectiveFeed) {
            if (!wasFeeding) {
                feedStartNs = now;
            }

            autoIntakeEnabled = false;
            wasFeeding = true;
            resetLoadTimers();

            setGate(true);

            double feedElapsedSec = (now - feedStartNs) / 1_000_000_000.0;
            if (feedElapsedSec < GATE_OPEN_DELAY_SEC) {
                targetIntakePower = 0.0;
                targetIndexerPower = INDEXER_FEED_POWER;
            } else {
                double activeFeedSec = feedElapsedSec - GATE_OPEN_DELAY_SEC;

                if (USE_PULSED_FEED) {
                    double cycle = FEED_ON_SEC + FEED_PAUSE_SEC;
                    double phase = activeFeedSec % cycle;
                    if (phase < FEED_ON_SEC) {
                        targetIntakePower = INTAKE_FEED_POWER;
                        targetIndexerPower = INDEXER_FEED_POWER;
                    } else {
                        targetIntakePower = 0.0;
                        targetIndexerPower = 0.0;
                    }
                } else {
                    targetIntakePower = INTAKE_FEED_POWER;
                    targetIndexerPower = INDEXER_FEED_POWER;
                }
            }

        } else {
            if (wasFeeding) {
                ballList.clear();
                resetLoadTimers();
                wasFeeding = false;
                feedReleaseNs = 0;
            }

            // PRIORIDAD 2: CARGA MANUAL
            if (manualIntake) {
                setGate(false);
                targetIntakePower = INTAKE_LOAD_POWER;
                targetIndexerPower = getLoadingIndexerPower();
            }
            // PRIORIDAD 3: CARGA AUTOMATICA
            else if (autoIntakeEnabled) {
                setGate(false);

                if (ballList.size() >= MAX_BALLS) {
                    targetIntakePower = 0.0;
                    targetIndexerPower = 0.0;
                    autoIntakeEnabled = false;
                } else {
                    targetIntakePower = INTAKE_LOAD_POWER;
                    targetIndexerPower = getLoadingIndexerPower();
                }
            }
            // REPOSO
            else {
                setGate(false);
                targetIntakePower = 0.0;
                targetIndexerPower = 0.0;
            }
        }

        intake.setPower(targetIntakePower);
        indexer.setPower(targetIndexerPower);
    }

    // =========================================
    // CONSUMIR PULSO DE VIBRACION
    // =========================================

    public boolean consumeBottomBallTrigger() {
        if (newBottomBallTrigger) {
            newBottomBallTrigger = false;
            return true;
        }
        return false;
    }

    // =========================================
    // AUTO INTAKE / RESET / GATE
    // =========================================

    public void toggleAutoIntake() {
        if (!autoIntakeEnabled && ballList.size() >= MAX_BALLS) {
            ballList.clear();
            resetLoadTimers();
        }
        autoIntakeEnabled = !autoIntakeEnabled;
    }

    public void resetCount() {
        ballList.clear();
        resetLoadTimers();
    }

    public void setGate(boolean open) {
        gateOpen = open;
        if (gate != null) {
            gate.setPosition(open ? GATE_OPEN : GATE_CLOSED);
        }
    }

    // =========================================
    // GETTERS
    // =========================================

    public boolean isAutoIntakeEnabled() { return autoIntakeEnabled; }
    public int getBallCount() { return ballList.size(); }
    public List<String> getBallList() { return ballList; }
    public boolean isGateOpen() { return gateOpen; }
    public boolean isBottomDetected() { return ballDetected; }
    public boolean isTopDetected() { return ballDetected; }
    public double getBottomCm() { return sensorCm; }
    public double getTopCm() { return sensorCm; }
    public int getBottomAlpha() { return 0; }
    public int getTopAlpha() { return 0; }
    public double getIntakeActualTPS() { return intake.getVelocity(); }
    public double getIndexerActualTPS() { return indexer.getVelocity(); }
    public double getIntakePower() { return intake.getPower(); }
    public double getIndexerPower() { return indexer.getPower(); }
    public boolean isIndexerLoadFinished() { return ballList.size() >= BALLS_TO_STOP_INDEXER && targetIndexerPower == 0.0; }

    // =========================================
    // STOP
    // =========================================

    public void stop() {
        autoIntakeEnabled = false;
        wasFeeding = false;
        feedReleaseNs = 0;
        targetIntakePower = 0.0;
        targetIndexerPower = 0.0;

        intake.setPower(0.0);
        indexer.setPower(0.0);

        resetLoadTimers();
        setGate(false);
    }
}
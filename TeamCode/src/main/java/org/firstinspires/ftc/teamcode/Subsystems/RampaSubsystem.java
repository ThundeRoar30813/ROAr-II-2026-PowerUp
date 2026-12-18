package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

@Config
public class RampaSubsystem {

    private final CRServo rampap;
    private final CRServo rampap2;
    private final DcMotor encoramp;

    private static final double TICKS_POR_REV_ENCODER = 8192.0;
    private static final double DIENTES_ENCODER = 12.0;
    private static final double DIENTES_RAMPA = 26.0;
    private static final double TICKS_POR_GRADO_RAMPA =
            (TICKS_POR_REV_ENCODER * (DIENTES_RAMPA / DIENTES_ENCODER)) / 360.0;

    // Configuracion de los 2 servos
    public static String SERVO1_NAME = "rampa";
    public static String SERVO2_NAME = "rampa2";
    public static boolean INVERTIR_SERVO_2 = true;

    public static int TICKS_ARRIBA = 0;
    public static int TICKS_OBJETIVO = 5570;

    // Ajuste fino para maxima precision (< 0.7 grados) sin tirones ni rebote
    public static double KP = 0.00045;
    public static int TOLERANCIA_TICKS = 35;
    public static double MIN_POWER = 0.13;
    public static double MAX_POWER = 0.58;

    // Fuerza minima continua arriba para que no caiga por gravedad/vibracion al disparar
    public static double HOLD_UP_POWER = -0.05;
    // Si sube hasta el tope fisico y se detiene ahi por 0.18s, recalibra su cero real automaticamente
    public static double AUTO_ZERO_STALL_SEC = 0.18;

    private int targetTicks = TICKS_ARRIBA;
    private boolean modoAutomatico = false;
    private boolean posicionArribaActiva = true;
    private int offsetTicks = 0;

    private int lastCheckTicks = 0;
    private long stallStartNs = 0;

    private boolean manualActivo = false;
    private double manualPower = 0.0;
    private double lastPower = 0.0;
    private String status = "INIT";

    public RampaSubsystem(HardwareMap hardwareMap) {
        rampap = hardwareMap.get(CRServo.class, SERVO1_NAME);
        rampap.setDirection(DcMotorSimple.Direction.FORWARD);
        rampap.setPower(0.0);

        rampap2 = hardwareMap.tryGet(CRServo.class, SERVO2_NAME);
        if (rampap2 != null) {
            rampap2.setDirection(INVERTIR_SERVO_2
                    ? DcMotorSimple.Direction.REVERSE
                    : DcMotorSimple.Direction.FORWARD);
            rampap2.setPower(0.0);
        }

        encoramp = hardwareMap.get(DcMotor.class, "mfl");
        encoramp.setDirection(DcMotorSimple.Direction.REVERSE);

        offsetTicks = readRawEncoder();
        lastCheckTicks = 0;
        targetTicks = TICKS_ARRIBA;
        modoAutomatico = false;
        posicionArribaActiva = true;
        status = "LISTA";
    }

    private int readRawEncoder() {
        return -encoramp.getCurrentPosition();
    }

    private void setServosPower(double power) {
        if (rampap != null) {
            rampap.setPower(power);
        }
        if (rampap2 != null) {
            rampap2.setDirection(INVERTIR_SERVO_2
                    ? DcMotorSimple.Direction.REVERSE
                    : DcMotorSimple.Direction.FORWARD);
            rampap2.setPower(power);
        }
    }

    public void irArriba() {
        targetTicks = TICKS_ARRIBA;
        posicionArribaActiva = true;
        stallStartNs = 0;
        if (getTicks() > TICKS_ARRIBA + TOLERANCIA_TICKS) {
            modoAutomatico = true;
        } else {
            modoAutomatico = false;
            status = "ARRIBA_OK";
        }
    }

    public void irAbajo() {
        targetTicks = TICKS_OBJETIVO;
        posicionArribaActiva = false;
        stallStartNs = 0;
        if (getTicks() < TICKS_OBJETIVO - TOLERANCIA_TICKS) {
            modoAutomatico = true;
        } else {
            modoAutomatico = false;
            status = "ABAJO_OK";
        }
    }

    public void zeroHere() {
        offsetTicks = readRawEncoder();
        lastCheckTicks = 0;
        stallStartNs = 0;
        targetTicks = TICKS_ARRIBA;
        modoAutomatico = false;
        posicionArribaActiva = true;
        status = "ZERO_OK";
    }

    public void setManualPower(double power) {
        modoAutomatico = false;
        manualActivo = true;
        manualPower = power;
    }

    public void update() {
        long now = System.nanoTime();
        int rawTicks = readRawEncoder();
        int ticksActuales = rawTicks - offsetTicks;
        int error = targetTicks - ticksActuales;

        double power = 0.0;

        if (manualActivo) {
            power = manualPower;
            manualActivo = false;
            status = "MANUAL";
        } else if (modoAutomatico) {
            boolean bajando = (targetTicks == TICKS_OBJETIVO);
            boolean llego = bajando
                    ? (ticksActuales >= TICKS_OBJETIVO - TOLERANCIA_TICKS)
                    : (ticksActuales <= TICKS_ARRIBA + TOLERANCIA_TICKS);

            // Auto-cero al subir: si topa fisicamente arriba antes de 0 ticks, fija ese tope como el 0 exacto
            if (!bajando && !llego) {
                if (Math.abs(ticksActuales - lastCheckTicks) <= 3) {
                    if (stallStartNs == 0) stallStartNs = now;
                    if ((now - stallStartNs) * 1e-9 >= AUTO_ZERO_STALL_SEC) {
                        offsetTicks = rawTicks;
                        ticksActuales = 0;
                        llego = true;
                    }
                } else {
                    stallStartNs = 0;
                }
            }
            lastCheckTicks = ticksActuales;

            if (llego) {
                modoAutomatico = false;
                stallStartNs = 0;
                if (bajando) {
                    power = 0.0;
                    status = "ABAJO_OK";
                } else {
                    power = HOLD_UP_POWER;
                    status = "ARRIBA_OK";
                }
            } else {
                double signo = bajando ? 1.0 : -1.0;
                double magnitud = Range.clip(Math.abs(error) * KP, MIN_POWER, MAX_POWER);
                power = signo * magnitud;
                status = bajando ? "BAJANDO" : "SUBIENDO";
            }
        } else {
            // Ya llego a su destino: mantiene presion suave si esta arriba para que no varie con la vibracion
            if (posicionArribaActiva) {
                power = HOLD_UP_POWER;
            } else {
                power = 0.0;
            }
        }

        lastPower = power;
        setServosPower(power);
    }

    public int getTicks() {
        return readRawEncoder() - offsetTicks;
    }

    public double getGrados() {
        return getTicks() / TICKS_POR_GRADO_RAMPA;
    }

    public boolean isReady() {
        return Math.abs(targetTicks - getTicks()) <= TOLERANCIA_TICKS;
    }

    public boolean hasFault() {
        return false;
    }

    public void clearFault() {
        zeroHere();
    }

    public String getStatus() {
        return status;
    }

    public double getPower() {
        return lastPower;
    }

    public void stop() {
        modoAutomatico = false;
        manualActivo = false;
        lastPower = 0.0;
        setServosPower(0.0);
    }
}
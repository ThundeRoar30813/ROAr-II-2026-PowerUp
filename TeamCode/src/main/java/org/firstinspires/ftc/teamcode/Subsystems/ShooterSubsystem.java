package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

@Config
public class ShooterSubsystem {

    public static double DEFAULT_TARGET_TPS = 1000.0;
    public static double MAX_TARGET_TPS = 2800.0;
    public static double NOMINAL_VOLTAGE = 12.5;

    // Ganancias ajustadas para recuperacion rapida entre disparos (altos BPS)
    public static double kP = 0.02050;
    public static double kI = 0.0;
    public static double kD = 0.000060;
    public static double kF = 0.000550;

    // Si una pelota baja los TPS mas de 65 ticks/s, mete 100% inmediato para recuperar
    public static double RECOVERY_BOOST_THRESHOLD_TPS = 65.0;

    public double integralLimit = 5000.0;

    private final DcMotorEx motor;
    private final VoltageSensor batteryVoltageSensor;

    private boolean enabled = false;
    private double targetTPS = DEFAULT_TARGET_TPS;
    private double actualTPS = 0;
    private double errorTPS = 0;
    private double outputPower = 0;

    private double integral = 0;
    private double lastError = 0;
    private long lastNs = 0;

    private double cachedVoltage = NOMINAL_VOLTAGE;
    private long lastVoltageReadNs = 0;
    private static final long VOLTAGE_READ_INTERVAL_NS = 250_000_000L;

    public ShooterSubsystem(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "shoot");
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);

        lastNs = System.nanoTime();
        updateVoltageCache(lastNs);
    }

    private void updateVoltageCache(long nowNs) {
        if (nowNs - lastVoltageReadNs >= VOLTAGE_READ_INTERVAL_NS || lastVoltageReadNs == 0) {
            double v = batteryVoltageSensor.getVoltage();
            if (Double.isFinite(v) && v > 6.0 && v < 16.0) {
                cachedVoltage = v;
            }
            lastVoltageReadNs = nowNs;
        }
    }

    public void toggle() {
        setEnabled(!enabled);
    }

    public void setEnabled(boolean enabled) {
        if (this.enabled != enabled) {
            integral = 0;
            lastError = 0;
            lastNs = System.nanoTime();
        }

        this.enabled = enabled;

        if (!enabled) {
            outputPower = 0;
            motor.setPower(0);
        }
    }

    public void setTargetTPS(double target) {
        if (!Double.isFinite(target)) return;
        targetTPS = Range.clip(target, 0, MAX_TARGET_TPS);
    }

    public void update() {
        long now = System.nanoTime();
        double dt = (now - lastNs) * 1e-9;
        lastNs = now;

        if (!Double.isFinite(dt) || dt <= 0 || dt > 0.15) {
            dt = 0.02;
        }

        updateVoltageCache(now);

        actualTPS = motor.getVelocity();

        if (!Double.isFinite(actualTPS)) {
            setEnabled(false);
            return;
        }

        errorTPS = targetTPS - actualTPS;

        if (!enabled) {
            outputPower = 0;
            motor.setPower(0);
            integral = 0;
            lastError = errorTPS;
            return;
        }

        // Boost instantaneo cuando una pelota impacta y frena el flywheel
        if (targetTPS > 200.0 && errorTPS > RECOVERY_BOOST_THRESHOLD_TPS) {
            outputPower = 1.0;
            motor.setPower(outputPower);
            lastError = errorTPS;
            return;
        }

        double derivative = (errorTPS - lastError) / dt;
        double voltageCompensation = NOMINAL_VOLTAGE / cachedVoltage;

        double nextIntegral = Range.clip(
                integral + errorTPS * dt,
                -integralLimit,
                integralLimit
        );

        double rawProposedPower =
                kP * errorTPS +
                        kI * nextIntegral +
                        kD * derivative +
                        kF * targetTPS;

        double compensatedProposed = rawProposedPower * voltageCompensation;

        if ((compensatedProposed < 1.0 || errorTPS < 0) &&
                (compensatedProposed > 0.0 || errorTPS > 0)) {
            integral = nextIntegral;
        }

        double rawFinalPower =
                kP * errorTPS +
                        kI * integral +
                        kD * derivative +
                        kF * targetTPS;

        outputPower = Range.clip(
                rawFinalPower * voltageCompensation,
                0.0,
                1.0
        );

        motor.setPower(outputPower);
        lastError = errorTPS;
    }

    public boolean isEnabled() {
        return enabled;
    }

    public double getTargetTPS() {
        return targetTPS;
    }

    public double getActualTPS() {
        return actualTPS;
    }

    public double getErrorTPS() {
        return errorTPS;
    }

    public double getPower() {
        return outputPower;
    }

    public double getBatteryVoltage() {
        return cachedVoltage;
    }

    public void stop() {
        setEnabled(false);
    }
}
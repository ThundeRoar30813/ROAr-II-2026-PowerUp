package org.firstinspires.ftc.teamcode.Autonomos.Paths.Red;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Autonomos.BioBuzzAutoRojoV2;

@Autonomous(name = "AutoRED1HigthArribaPark", group = "Competencia")
public class AutoRED1HigthArribaPark extends BioBuzzAutoRojoV2 {

    @Override
    protected void buildRoutine() {
        configure(true, true, true);
        setAutoTPSOffset(0.0);

        // 0. Pose inicial (Zona Superior Rojo)
        setStart(35.88, 131.03, -90.0);

        // 1. Pre-apunta torreta y sube flywheel antes de disparar la precarga
        lineToAndPrepShoot(35.88, 128.0, -90.0, "0. Preparar Tiro Precarga");
        relocalizeTurretCluster("1. Enfocar Cluster Rojo Arriba");
        shoot(2.5, "2. Tiro Inicial Precarga");

        // 2. Ir directo a Park
        lineTo(8.14, 118.7, -90.0, "3. Park");
        stopCollectAndRampUp();
    }
}
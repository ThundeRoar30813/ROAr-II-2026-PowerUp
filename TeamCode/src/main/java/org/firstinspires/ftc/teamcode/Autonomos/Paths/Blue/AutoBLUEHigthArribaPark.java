package org.firstinspires.ftc.teamcode.Autonomos.Paths.Blue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Autonomos.BioBuzzAutoAzulV2;

@Autonomous(name = "AutoBLUE1HigthArribaPark", group = "Competencia")
public class AutoBLUEHigthArribaPark extends BioBuzzAutoAzulV2 {

    @Override
    protected void buildRoutine() {
        configure(true, true, true);
        setAutoTPSOffset(0.0);

        // 0. Pose inicial invertida (144 - X, 144 - Y, -90 + 180 = 90°)
        setStart(108.12, 12.97, 90.0);

        // 1. Pre-apunta torreta y sube flywheel antes de disparar la precarga
        lineToAndPrepShoot(108.12, 16.0, 90.0, "0. Preparar Tiro Precarga");
        relocalizeTurretCluster("1. Enfocar Cluster Azul Abajo");
        shoot(2.5, "2. Tiro Inicial Precarga");

        // 2. Ir directo a Park
        lineTo(135.86, 25.3, 90.0, "3. Park");
        stopCollectAndRampUp();
    }
}
package org.firstinspires.ftc.teamcode.Autonomos.Paths.Blue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Autonomos.BioBuzzAutoAzulV2;



@Autonomous(name = "AutoLambot AZULL", group = "Competencia")
public class AutoLambotconjunto extends BioBuzzAutoAzulV2 {

    @Override
    protected void buildRoutine() {
        configure(true, true, true);
        setAutoTPSOffset(0.0);

        // 0. Pose inicial invertida (144 - X, 144 - Y, 90 + 180 = -90°)
        setStart(99.4084, 134.9212, -90.0);
        shoot(2.5, "djawdja");


        // 8. hacerpark
        lineTo(130.1526, 53.9207, -90.0, "8. HACER PARK");
        relocalizeTurretCluster("dawd");

    }
}
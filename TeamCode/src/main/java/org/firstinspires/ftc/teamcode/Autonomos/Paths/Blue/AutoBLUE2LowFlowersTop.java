package org.firstinspires.ftc.teamcode.Autonomos.Paths.Blue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Autonomos.BioBuzzAutoAzulV2;

/**
 * Rutina autonoma Azul iniciando desde el OTRO LADO (Zona Superior Y > 72).
 * Espejo exacto en Y (144 - Y) y angulo (-Heading) respecto a AutoBLUE2HigthFlowers.
 */


@Disabled

@Autonomous(name = "AutoBLUE2LowFlowersTop", group = "Competencia")
public class AutoBLUE2LowFlowersTop extends BioBuzzAutoAzulV2 {

    @Override
    protected void buildRoutine() {
        configure(true, true, true);
        setAutoTPSOffset(0.0);

        // 0. Pose inicial en lado Superior Azul (144 - 9.723 = 134.277, heading -90°)
        setStart(109.4416, 134.277, -90.0);
        shoot(1.5, "0. Tiro Inicial Precarga");

        // 1. Esquina superior derecha Azul (giro lineal -90 -> 90) y recolectar
        startCollectAndRampDown();
        lineToLinearHeading(136.0521, 131.7389, 90.0, "1. Ir a esquina sup Azul");
        lineTo(136.2934, 134.7854, 90.0, "2. Entrar esquina sup Azul");
        lineTo(136.0813, 128.0773, 90.0, "3. Salir esquina sup Azul");
        collectUntilFull(0.8, "3b. Asegurar carga esquina");
        stopCollectAndRampUp();

        // 2. Cruzar a zona inferior Azul (giro lineal 90 -> -90) pre-acelerando shooter y disparar
        lineToLinearHeadingAndPrepShoot(97.2969, 23.2121, -90.0, "4. Ir a disparar abajo");
        relocalizeTurretCluster("Reenfocar Cluster Azul Bottom");
        shoot(1.5, "4b. Disparar ronda 2");

        // 3. Bajar rampa, recoger flower baja y subir rampa para disparar
        startCollectAndRampDown();
        lineTo(97.2995, 12.3101, -90.0, "5. Ir por flower baja");
        waitSeconds(0.5, "5a. Estabilizar flower baja");
        collectUntilFull(1.0, "5b. Recolectar flower baja");
        lineToAndPrepShoot(97.2312, 16.6318, -90.0, "6. Retroceder flower baja");
        stopCollectAndRampUp();
        shoot(1.5, "6b. Disparar ronda 3");

        // 4. Ir a flower media 1 (giro lineal -90 -> 0° mirando pared derecha Azul)
        startCollectAndRampDown();
        lineToLinearHeading(126.1649, 97.923, 0.0, "7. Ir a flower media 1");
        lineTo(133.5197, 98.1632, 0.0, "8. Recoger flower media 1");
        collectUntilFull(1.0, "8b. Asegurar flower media 1");
        stopCollectAndRampUp();

        // 5. Ir a zona de tiro superior Azul (giro lineal 0 -> -90) y disparar
        lineToLinearHeadingAndPrepShoot(96.4903, 133.0054, -90.0, "9. Ir a disparar arriba");
        relocalizeTurretCluster("Reenfocar Cluster Azul Top");
        shoot(1.5, "9b. Disparar ronda 4");

        // 6. Ir a segunda flower media (giro lineal -90 -> 0°) y recoger
        startCollectAndRampDown();
        lineToLinearHeading(120.3225, 73.6133, 0.0, "10. Ir a flower media 2");
        lineTo(133.3077, 73.2672, 0.0, "11. Recoger flower media 2");
        collectUntilFull(1.0, "11b. Asegurar flower media 2");
        stopCollectAndRampUp();

        // 7. Ultimo disparo y park final inferior Azul
        lineToLinearHeadingAndPrepShoot(97.0613, 133.3511, -90.0, "12. Ir a ultimo tiro");
        shoot(1.4, "12b. Disparar ronda 5");
        lineTo(132.841, 23.0974, -90.0, "13. Park final Azul");
    }
}
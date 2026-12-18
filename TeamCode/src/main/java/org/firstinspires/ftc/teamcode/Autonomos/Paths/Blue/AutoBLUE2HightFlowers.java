package org.firstinspires.ftc.teamcode.Autonomos.Paths.Blue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Autonomos.BioBuzzAutoAzulV2;
import org.firstinspires.ftc.teamcode.Autonomos.BioBuzzAutoRojoV2;

/**
 * Rutina autonoma AutoRED2HigthFlowers sincronizada con tus 13 trayectorias de Pedro Pathing.
 * Incluye giros lineales en tramos largos, control automatico de rampa/intake y LEDs goBILDA Prism.
 */
@Disabled
@Autonomous(name = "AutoBLUE2HigthFlowers", group = "Competencia")
public class AutoBLUE2HightFlowers extends BioBuzzAutoAzulV2 {

    @Override
    protected void buildRoutine() {
        configure(true, true, true);
        setAutoTPSOffset(0.0);

        // 0. Pose inicial exacta de tus Paths
        setStart(34.5584, 9.723, 90.0);
        shoot(1.5, "0. Tiro Inicial Precarga");

        // 1. path1 -> point2 -> point3: Ir a la esquina (giro lineal 90 -> -90) y recolectar

        lineTo(7.7066, 9.2146, -90.0, "2. Entrar esquina (point2)");
        lineTo(7.9187, 15.9227, -90.0, "3. Salir esquina (point3)");
        collectUntilFull(0.8, "3b. Asegurar carga esquina");
        stopCollectAndRampUp();

        // 2. point4: Cruzar a zona superior (giro lineal -90 -> 90) pre-acelerando shooter y disparar
        lineToLinearHeadingAndPrepShoot(46.7031, 120.7879, 90.0, "4. Ir a disparar arriba (point4)");
        relocalizeTurretCluster("Reenfocar Cluster Rojo Top");
        shoot(1.5, "4b. Disparar ronda 2");

        // 3. point5 -> point6: Bajar rampa, recoger flower alta y subir rampa para disparar
        startCollectAndRampDown();
        lineTo(46.7005, 131.6899, 90.0, "5. Ir por flower alta (point5)");
        waitSeconds(1.0,"Esperar");
        collectUntilFull(1.0, "5b. Recolectar flower alta");
        lineToAndPrepShoot(46.7688, 127.3682, 90.0, "6. Retroceder flower alta (point6)");
        stopCollectAndRampUp();
        shoot(1.5, "6b. Disparar ronda 3");

        // 4. point7 -> point8: Ir a flower media (giro lineal 90 -> 180) con rampa abajo e intake encendido
        startCollectAndRampDown();
        lineToLinearHeading(17.8351, 46.077, 180.0, "7. Ir a flower media 1 (point7)");
        lineTo(10.4803, 45.8368, 180.0, "8. Recoger flower media 1 (point8)");
        collectUntilFull(1.0, "8b. Asegurar flower media 1");
        stopCollectAndRampUp();

        // 5. point9: Ir a zona de tiro inferior (giro lineal 180 -> 90) y disparar
        lineToLinearHeadingAndPrepShoot(47.5097, 10.9946, 90.0, "9. Ir a disparar abajo (point9)");
        relocalizeTurretCluster("Reenfocar Cluster Rojo Bottom");
        shoot(1.5, "9b. Disparar ronda 4");

        // 6. point10 -> point11: Ir a segunda flower media (giro lineal 90 -> 180) y recoger
        startCollectAndRampDown();
        lineToLinearHeading(23.6775, 70.3867, 180.0, "10. Ir a flower media 2 (point10)");
        lineTo(10.6923, 70.7328, 180.0, "11. Recoger flower media 2 (point11)");
        collectUntilFull(1.0, "11b. Asegurar flower media 2");
        stopCollectAndRampUp();

        // 7. point12 -> point13: Ultimo disparo y park final
        lineToLinearHeadingAndPrepShoot(46.9387, 10.6489, 90.0, "12. Ir a ultimo tiro (point12)");
        shoot(1.4, "12b. Disparar ronda 5");
        lineTo(11.159, 120.9026, 90.0, "13. Park final (point13)");
    }
}
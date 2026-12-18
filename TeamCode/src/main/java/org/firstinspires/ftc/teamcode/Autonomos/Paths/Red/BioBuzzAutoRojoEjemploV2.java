package org.firstinspires.ftc.teamcode.Autonomos.Paths.Red;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Autonomos.BioBuzzAutoRojoV2;

/**
 * Rutina autonoma Rojo V2 generada exactamente con tus trayectorias de Pedro Pathing.
 * Hereda de BioBuzzAutoRojoV2 (con luces goBILDA Prism integradas).
 */

@Disabled
@Autonomous(name = "BioBuzzAutoRojoEjemploV2 PROBARRRR", group = "Competencia")
public class BioBuzzAutoRojoEjemploV2 extends BioBuzzAutoRojoV2 {

    @Override
    protected void buildRoutine() {
        configure(true, true, true);
        setAutoTPSOffset(0.0);

        // 0. Pose inicial exacta de tus Paths
        setStart(44.5916, 9.0788, 90.0);

        // 1. adelanteydisparar -> dispara precarga
        lineToAndPrepShoot(44.8057, 12.3719, 90.0, "1. ADELANTE Y DISPARAR");
        shoot(2.5, "TIRO PRECARGA");

        // 2. ir1posicionfloerfinalsacarrampa (Curva cubica) + sacar rampa/intake
        curveTo(
                5.6226, 14.968,
                29.9406, 41.2874,
                20.5703, 60.5805, 180.0,
                "2. IR POSICION FLOWER 1"
        );
        startCollectAndRampDown();
        waitSeconds(1.2, "Esperar");

        // 3. path32posicionfloweradelante -> absorbe pelotas
        lineTo(12.80, 60.6896, 180.0, "3. POSICION FLOWER ADELANTE");
        collectUntilFull(1.6, "RECOLECTANDO FLOWER 1");

        // 4. atrasflowerysubirrampa -> sube rampa y apaga intake
        lineTo(20.5463, 60.8509, 180.0, "4. ATRAS FLOWER Y SUBIR RAMPA");
        stopCollectAndRampUp();

        // 5. iradispararsegundaysegundafloerybajarrampa (Curva cuadratica hacia zona superior)
        curveTo(
                30.5411, 115.1691,
                47.2773, 111.5013, 90.0,
                "5. IR A DISPARAR SEGUNDA Y BAJAR RAMPA"
        );
        relocalizeTurretCluster("REENFOCAR CLUSTER ROJO TOP");
        shoot(1.5, "TIRO SEGUNDA RONDA");
        startCollectAndRampDown();
        waitSeconds(1.0, "djadwj");

        // 6. iraposicionflower -> recoge segunda tanda
        lineTo(47.2385, 125.6621, 90.0, "6. IR POSICION FLOWER 2");
        collectUntilFull(1.6, "RECOLECTANDO FLOWER 2");

        // 7. iratrasfloerrampaarribaydisparar -> sube rampa y dispara
        lineToAndPrepShoot(47.1855, 118.6143, 90.0, "7. ATRAS FLOWER RAMPA ARRIBA");
        stopCollectAndRampUp();
        shoot(1.6, "TIRO TERCERA RONDA");

        // 8. hacerpark
        lineTo(9.8474, 120.0793, 90.0, "8. HACER PARK");
    }
}

package org.firstinspires.ftc.teamcode.Autonomos.Paths.Red;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Autonomos.BioBuzzAutoRojoV2;

/**
 - Rutina autonoma Rojo V2 con curvas Bezier optimizadas para evitar derrape en chasis pesado (15 kg).
 - Actualizada con los nuevos puntos de control suaves y puntos de destino exactos.
 */
@Autonomous(name = "BioBuzzAutoRojoOpti+mizarRuta2HigthFlowers", group = "Competencia")
public class BioBuzzAutoRojoOptimizarRuta2HigthFlowers extends BioBuzzAutoRojoV2 {

    @Override
    protected void buildRoutine() {
        configure(true, true, true);
        setAutoTPSOffset(0.0);

        // 0. Pose inicial exacta de tus Paths
        setStart(44.5916, 9.0788, 90.0);

        // 1. adelanteydisparar -> dispara precarga
        shoot(2.6, "TIRO PRECARGA");

        // 2. ir1posicionfloerfinalsacarrampa (Curva cubica suavizada) + sacar rampa/intake
        curveTo(
                32.9256, 43.2073,
                21.039, 54.8155,
                20.5703, 60.5805, 180.0,
                "2. IR POSICION FLOWER 1"
        );
        startCollectAndRampDown();
        waitSeconds(0.6, "Esperar bajada rampa");

        // 3. path32posicionfloweradelante -> absorbe pelotas
        lineTo(14.0, 60.6896, 180.0, "3. POSICION FLOWER ADELANTE");
        collectUntilFull(2.8, "RECOLECTANDO FLOWER 1");


        // 4. atrasflowerysubirrampa -> sube rampa y apaga intake
        lineTo(20.5463, 60.8509, 180.0, "4. ATRAS FLOWER Y SUBIR RAMPA");


        // 5. iradispararsegundaysegundafloerybajarrampa (Curva cuadratica suavizada hacia zona superior)
        curveTo(
                37.3276, 101.8484,
                47.203, 123.2, 90.0,
                "5. IR A DISPARAR SEGUNDA Y BAJAR RAMPA"
        );

        setTurretOffset(40.0);

        //relocalizeTurretCluster("REENFOCAR CLUSTER ROJO TOP");
        shoot(2.2, "TIRO SEGUNDA RONDA");
        startCollectAndRampDown();
        waitSeconds(0.6, "Esperar bajada rampa 2");

        // 6. iraposicionflower -> recoge segunda tanda
        lineTo(44.2385, 128.5, 90.0, "6. IR POSICION FLOWER 2");
        collectUntilFull(1.6, "RECOLECTANDO FLOWER 2");

        // 7. iratrasfloerrampaarribaydisparar -> sube rampa y dispara

        shoot(2.2, "TIRO TERCERA RONDA");

        // 8. hacerpark

        lineTo(9.8474, 120.0793, 90.0, "8. HACER PARK");
        stopCollectAndRampUp();

    }
}


package org.firstinspires.ftc.teamcode.Autonomos.Paths.Red;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Autonomos.BioBuzzAutoRojoV2;

/**
 - Rutina autonoma Rojo V2 con curvas Bezier optimizadas para evitar derrape en chasis pesado (15 kg).
 - Actualizada con los nuevos puntos de control suaves y puntos de destino exactos.
 */
@Autonomous(name = "AutoRojoPlayofsss", group = "Competencia")
public class autoplayoffs extends BioBuzzAutoRojoV2 {

    @Override
    protected void buildRoutine() {
        configure(true, true, true);
        setAutoTPSOffset(0.0);

        // 0. Pose inicial exacta de tus Paths
        setStart(44.5916, 9.0788, 90.0);

        // 1. adelanteydisparar -> dispara precarga
        shoot(4.6, "TIRO PRECARGA");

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
        lineTo(13.90, 60.6896, 180.0, "3. POSICION FLOWER ADELANTE");
        collectUntilFull(2.8, "RECOLECTANDO FLOWER 1");


        // 4. atrasflowerysubirrampa -> sube rampa y apaga intake
        lineTo(20.5463, 60.8509, 180.0, "4. ATRAS FLOWER Y SUBIR RAMPA");

        stopCollectAndRampUp();
        // 5. iradispararsegundaysegundafloerybajarrampa (Curva cuadratica suavizada hacia zona superior)
//        curveTo(
//                37.3276, 101.8484,
//                11.203, 132.2, 90.0,
//                "5. IR A DISPARAR SEGUNDA Y BAJAR RAMPA"
//        );
//
//        setTurretOffset(-50.0);
//
//        //relocalizeTurretCluster("REENFOCAR CLUSTER ROJO TOP");
//        shoot(2.2, "TIRO SEGUNDA RONDA");



        // 8. hacerpark

        lineTo(10.8474, 90.0793, 90.0, "8. HACER PARK");
        stopCollectAndRampUp();

    }
}

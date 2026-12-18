package org.firstinspires.ftc.teamcode.Autonomos.Paths.Blue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Autonomos.BioBuzzAutoAzulV2;

/**
 * Rutina autonoma Azul V2 (espejo en X, Y y Heading +180° respecto a Rojo V2)
 * con curvas Bezier optimizadas para chasis pesado (15 kg).
 */
@Autonomous(name = "AUTOPLAYOFFSBLUE", group = "Competencia")
public class autoplayoffsblue extends BioBuzzAutoAzulV2 {

    @Override
    protected void buildRoutine() {
        configure(true, true, true);
        setAutoTPSOffset(0.0);

        // 0. Pose inicial invertida (144 - X, 144 - Y, 90 + 180 = -90°)
        setStart(99.4084, 134.9212, -90.0);

        // 1. adelanteydisparar -> dispara precarga
        shoot(4.2, "TIRO PRECARGA");

        // 2. ir1posicionfloerfinalsacarrampa (Curva cubica suavizada) + sacar rampa/intake
        // Heading 180° + 180° = 0.0°
        curveTo(
                111.0744, 100.7927,
                122.9610, 89.1845,
                123.4297, 83.4195, 0.0,
                "2. IR POSICION FLOWER 1"
        );
        startCollectAndRampDown();
        waitSeconds(0.6, "Esperar bajada rampa");

        // 3. path32posicionfloweradelante -> absorbe pelotas
        lineTo(129.50, 83.3104, 0.0, "3. POSICION FLOWER ADELANTE");
        collectUntilFull(2.8, "RECOLECTANDO FLOWER 1");

        // 4. atrasflowerysubirrampa -> sube rampa y apaga intake
        lineTo(123.4537, 83.1491, 0.0, "4. ATRAS FLOWER Y SUBIR RAMPA");

        stopCollectAndRampUp();



        // 8. hacerpark
        lineTo(129.1526, 51.9207, -90.0, "8. HACER PARK");

    }
}
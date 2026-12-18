package org.firstinspires.ftc.teamcode.Autonomos.Paths;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Autonomos.BioBuzzAutoBase;

@Autonomous(name = "3 - COMPLETO 2 GRADIENTES (AZUL)", group = "Competencia")
public class AutoNivel3_Completo_Azul extends BioBuzzAutoBase {

    @Override
    protected void buildRoutine() {
        // isBlue = true (Azul), Turret = true, Shooter = true, Ramp = true
        configure(true, true, true, true);

        // Coordenadas base en Rojo -> BioBuzzAutoBase las rota 180° automaticamente para Azul
        setStart(44.5916, 9.0788, 90);

        // 1. Adelante y disparar precargas (Tag 43 arriba-derecha Azul)
        lineTo(44.81, 12.37, 90, "Adelante y disparar");
        shoot(2.3, "Tiro inicial");
        waitSeconds(0.5, "Estabilizar");

        // 2. Primera flower: curva + bajar rampa + entrar + absorber + regresar
        curveTo(5.62, 14.97, 29.94, 41.29, 20.89, 60.0309, 180, "Ir 1ra flower");
        startCollectAndRampDown();
        waitSeconds(0.8, "Esperar mientras baja rampa");
        lineTo(15.0, 60.5961, 180, "Entrar 1ra flower");
        waitSeconds(2.5, "Absorber 1ra flower");
        lineTo(20.758, 60.727, 180, "Atras flower y subir rampa");
        waitSeconds(0.5, "Absorber 1ra flower");
        lineTo(15.0, 60.5961, 180, "Entrar 1ra flower");
        waitSeconds(2.0, "Absorber 1ra flower");
        stopCollectAndRampUp();

        // 3. Segunda flower (mitad inferior -> cambia solo a Tag 40 y tabla en espejo)
        curveTo(30.5411, 111.1691, 46.9971, 113.3547, 90, "Ir 2da flower");
        relocalizeTurretOnly("Corregir punteria torreta con Limelight");
        waitSeconds(0.35, "Enganchar Tag 40 con Limelight");
        shoot(2.5, "Segundo Tiro");

        startCollectAndRampDown();
        waitSeconds(0.8, "Esperar rampa");
        lineTo(46.2385, 126.3903, 90, "Entrar 2da flower");
        waitSeconds(1.5, "Absorber 2da flower");
        stopCollectAndRampUp();
        lineTo(46.9204, 123.9218, 90, "Atras flower y subir rampa");
        shoot(2.5, "Disparar tanda 2");

        // 4. Recta final a Park Azul (abajo a la derecha)
        lineTo(9.00, 120.0, 90, "Atras hacia park");
    }
}
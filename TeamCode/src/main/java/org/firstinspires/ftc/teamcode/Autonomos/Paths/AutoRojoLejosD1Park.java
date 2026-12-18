package org.firstinspires.ftc.teamcode.Autonomos.Paths;

import org.firstinspires.ftc.teamcode.Autonomos.BioBuzzAutoBase;

public class AutoRojoLejosD1Park extends BioBuzzAutoBase {
    @Override
    protected void buildRoutine() {
        // isBlue = false (Rojo), Turret = true, Shooter = true, Ramp = true
        configure(false, true, true, true);

        setStart(12.45, 0, 90);
        shoot(2.5, "TiroInicial");
        waitSeconds(0.3,"Esperar");

        curveTo(12.45,0, 9.86, 94.2, 90, "Va a parkear" );

    }
}

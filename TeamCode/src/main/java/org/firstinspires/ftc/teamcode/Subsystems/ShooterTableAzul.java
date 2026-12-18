package org.firstinspires.ftc.teamcode.Subsystems;

import java.util.Arrays;
import java.util.Comparator;

public class ShooterTableAzul {

    // Matriz exclusiva Alianza AZUL en coordenadas reales de Pedro Pathing (X: 72..144, Y: 0..144)
    // Formato: { X_REAL_AZUL, Y_REAL_AZUL, TPS, HOOD_LEVEL }
    private static final double[][] DATA_AZUL = {
            // Zona Superior Azul (Scoring Tags 45-42) - Espejo en X (144 - X_ROJO) y Y (144 - Y_ROJO)
            {94.97, 136.37, 730.0, 5.0},
            {98.00, 135.00, 735.0, 5.0},
            {98.00, 128.00, 720.0, 5.0},
            {98.00, 118.00, 740.0, 5.0},
            {85.00, 135.00, 725.0, 5.0},
            {85.00, 125.00, 720.0, 5.0},
            {85.00, 115.00, 690.0, 3.0},
            {83.00, 135.00, 725.0, 5.0},
            {83.00, 125.00, 695.0, 4.0},
            {83.00, 114.00, 695.0, 3.0},
            {109.00, 135.00, 730.0, 5.0},
            {109.00, 125.00, 710.0, 5.0},
            {109.00, 115.00, 695.0, 4.0},
            {119.00, 132.00, 720.0, 5.0},
            {119.00, 122.00, 710.0, 5.0},
            {119.00, 112.00, 705.0, 3.0},

            // Zona Inferior Azul (Audience Tags 38-41) - Espejo en X (144 - X_ROJO)
            {83.86,   5.42, 730.0, 5.0},
            {98.00,   9.00, 735.0, 5.0},
            {98.00,  16.00, 720.0, 5.0},
            {98.00,  26.00, 740.0, 5.0},
            {85.00,   9.00, 725.0, 5.0},
            {85.00,  19.00, 720.0, 5.0},
            {85.00,  29.00, 690.0, 3.0},
            {83.00,   9.00, 725.0, 5.0},
            {83.00,  19.00, 695.0, 4.0},
            {83.00,  30.00, 695.0, 3.0},
            {109.00,  9.00, 730.0, 5.0},
            {109.00, 19.00, 710.0, 5.0},
            {109.00, 29.00, 695.0, 4.0},
            {119.00, 12.00, 720.0, 5.0},
            {119.00, 22.00, 710.0, 5.0},
            {119.00, 32.00, 705.0, 3.0}
    };

    public static int NEIGHBORS = 3;
    public static double POWER = 3.0;

    public static class Result {
        public final double tps;
        public final double hoodInterpolated;
        public final int hoodLevel;
        public final double nearestDistance;

        public Result(double tps, double hood, double nearestDistance) {
            this.tps = tps;
            this.hoodInterpolated = hood;
            this.hoodLevel = Math.max(1, Math.min(5, (int) Math.round(hood)));
            this.nearestDistance = nearestDistance;
        }
    }

    private static class Neighbor {
        double distance;
        double tps;
        double hood;

        Neighbor(double distance, double tps, double hood) {
            this.distance = distance;
            this.tps = tps;
            this.hood = hood;
        }
    }

    public static Result calculate(double x, double y) {
        if (!Double.isFinite(x) || !Double.isFinite(y)) {
            return null;
        }

        Neighbor[] neighbors = new Neighbor[DATA_AZUL.length];

        for (int i = 0; i < DATA_AZUL.length; i++) {
            double distance = Math.hypot(x - DATA_AZUL[i][0], y - DATA_AZUL[i][1]);

            if (distance < 0.5) {
                return new Result(DATA_AZUL[i][2], DATA_AZUL[i][3], distance);
            }

            neighbors[i] = new Neighbor(distance, DATA_AZUL[i][2], DATA_AZUL[i][3]);
        }

        Arrays.sort(neighbors, Comparator.comparingDouble(n -> n.distance));

        int count = Math.max(1, Math.min(NEIGHBORS, DATA_AZUL.length));

        double total = 0.0;
        double weightedTPS = 0.0;
        double weightedHood = 0.0;

        for (int i = 0; i < count; i++) {
            Neighbor n = neighbors[i];
            double weight = 1.0 / Math.pow(n.distance, Math.max(0.1, POWER));

            total += weight;
            weightedTPS += n.tps * weight;
            weightedHood += n.hood * weight;
        }

        return new Result(
                weightedTPS / total,
                weightedHood / total,
                neighbors[0].distance
        );
    }
}
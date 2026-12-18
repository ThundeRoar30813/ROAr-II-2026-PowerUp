package org.firstinspires.ftc.teamcode.Subsystems;

import java.util.Arrays;
import java.util.Comparator;

public class ShooterTableRojo {

    // Matriz exclusiva Alianza ROJA en coordenadas reales de Pedro Pathing (X: 0..72, Y: 0..144)
    // Formato: { X_REAL_ROJO, Y_REAL_ROJO, TPS, HOOD_LEVEL }
    private static final double[][] DATA_ROJO = {
            // Zona Inferior Rojo (Audience Tags 34-37) - Calibracion real (-5 TPS)
            {46.0,   9.0, 730.0, 5.0},
            {46.0,  16.0, 715.0, 5.0},
            {46.0,  26.0, 735.0, 5.0},
            {59.0,   9.0, 720.0, 5.0},
            {59.0,  19.0, 715.0, 5.0},
            {59.0,  29.0, 685.0, 3.0},
            {61.0,   9.0, 720.0, 5.0},
            {61.0,  19.0, 690.0, 4.0},
            {61.0,  30.0, 690.0, 3.0},
            {35.0,   9.0, 725.0, 5.0},
            {35.0,  19.0, 705.0, 5.0},
            {35.0,  29.0, 690.0, 4.0},
            {25.0,  12.0, 715.0, 5.0},
            {25.0,  22.0, 705.0, 5.0},
            {25.0,  32.0, 700.0, 3.0},
            {44.0,   9.0, 735.0, 5.0},

            // Zona Superior Rojo (Scoring Tags 33-30) - Espejo en Y (144 - Y) (-5 TPS)
            {46.0, 135.0, 730.0, 5.0},
            {46.0, 128.0, 715.0, 5.0},
            {46.0, 118.0, 735.0, 5.0},
            {59.0, 135.0, 720.0, 5.0},
            {59.0, 125.0, 715.0, 5.0},
            {59.0, 115.0, 685.0, 3.0},
            {61.0, 135.0, 720.0, 5.0},
            {61.0, 125.0, 690.0, 4.0},
            {61.0, 114.0, 690.0, 3.0},
            {35.0, 135.0, 725.0, 5.0},
            {35.0, 125.0, 705.0, 5.0},
            {35.0, 115.0, 690.0, 4.0},
            {25.0, 132.0, 715.0, 5.0},
            {25.0, 122.0, 705.0, 5.0},
            {25.0, 112.0, 700.0, 3.0},
            {43.0, 129.0, 740.0, 4.0},
            {44.0, 125.0, 710.0, 4.0},
            {44.0, 130.0, 720.0, 5.0},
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

        Neighbor[] neighbors = new Neighbor[DATA_ROJO.length];

        for (int i = 0; i < DATA_ROJO.length; i++) {
            double distance = Math.hypot(x - DATA_ROJO[i][0], y - DATA_ROJO[i][1]);

            if (distance < 0.5) {
                return new Result(DATA_ROJO[i][2], DATA_ROJO[i][3], distance);
            }

            neighbors[i] = new Neighbor(distance, DATA_ROJO[i][2], DATA_ROJO[i][3]);
        }

        Arrays.sort(neighbors, Comparator.comparingDouble(n -> n.distance));

        int count = Math.max(1, Math.min(NEIGHBORS, DATA_ROJO.length));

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
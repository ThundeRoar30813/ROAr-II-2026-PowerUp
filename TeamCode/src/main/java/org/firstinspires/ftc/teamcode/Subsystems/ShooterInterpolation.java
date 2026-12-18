package org.firstinspires.ftc.teamcode.Subsystems;

import java.util.Arrays;
import java.util.Comparator;

public class ShooterInterpolation {

    private static final double[][] DATA = {
            // --- NUEVOS PUNTOS CALIBRADOS ---
            {45, 10, 750, 5},
            {58, 46, 740, 5}, // Reflejado desde Y=98 (144 - 98 = 46) para simetria de cuadrantes
            {28, 10, 765, 5},
            {34, 25, 745, 5},
            {24, 27, 760, 5},
            {12, 29, 765, 5},
            {59, 27, 740, 5},
            {57, 18, 735, 5},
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
            throw new IllegalArgumentException("Coordenadas invalidas");
        }

        Neighbor[] neighbors = new Neighbor[DATA.length];

        for (int i = 0; i < DATA.length; i++) {
            double distance = Math.hypot(x - DATA[i][0], y - DATA[i][1]);

            if (distance < 0.5) {
                return new Result(DATA[i][2], DATA[i][3], distance);
            }

            neighbors[i] = new Neighbor(distance, DATA[i][2], DATA[i][3]);
        }

        Arrays.sort(neighbors, Comparator.comparingDouble(n -> n.distance));

        int count = Math.max(1, Math.min(NEIGHBORS, DATA.length));

        double total = 0;
        double weightedTPS = 0;
        double weightedHood = 0;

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
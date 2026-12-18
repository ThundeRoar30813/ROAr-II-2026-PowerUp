package org.firstinspires.ftc.teamcode.Commands.turret;

import com.acmerobotics.dashboard.config.Config;

@Config
public class AprilTagCluster {

    // =========================================================
    // PUNTOS FIJOS DIRECTOS DE PUNTERIA POR ODOMETRIA (X, Y)
    // =========================================================
    // Rojo Arriba (Y > 72)
    public static double RED_TOP_FIXED_X = 53.64;
    public static double RED_TOP_FIXED_Y = 83.06;

    // Rojo Abajo (Y <= 72)
    public static double RED_BOTTOM_FIXED_X = 57.44;
    public static double RED_BOTTOM_FIXED_Y = 56.73;

    // Azul Arriba (Y > 72)
    public static double BLUE_TOP_FIXED_X = 84.63;
    public static double BLUE_TOP_FIXED_Y = 81.23;

    // Azul Abajo (Y <= 72)
    public static double BLUE_BOTTOM_FIXED_X = 84.82;
    public static double BLUE_BOTTOM_FIXED_Y = 52.52;

    // Coordenadas individuales de referencia (conservadas por compatibilidad)
    public static double TAG33_X = 50.61, TAG33_Y = 83.35;
    public static double TAG32_X = 55.21, TAG32_Y = 83.15;
    public static double TAG31_X = 59.99, TAG31_Y = 82.95;
    public static double TAG30_X = 64.59, TAG30_Y = 82.75;

    public static double TAG34_X = 50.99, TAG34_Y = 55.00;
    public static double TAG35_X = 55.59, TAG35_Y = 56.34;
    public static double TAG36_X = 60.18, TAG36_Y = 57.68;
    public static double TAG37_X = 64.78, TAG37_Y = 59.02;

    public static double TAG45_X = 75.30, TAG45_Y = 82.38;
    public static double TAG44_X = 81.43, TAG44_Y = 82.57;
    public static double TAG43_X = 87.56, TAG43_Y = 82.76;
    public static double TAG42_X = 93.69, TAG42_Y = 82.95;

    public static double TAG38_X = 77.35, TAG38_Y = 57.59;
    public static double TAG39_X = 81.95, TAG39_Y = 56.25;
    public static double TAG40_X = 86.55, TAG40_Y = 54.91;
    public static double TAG41_X = 91.15, TAG41_Y = 53.57;

    public enum ClusterType {
        RED_SCORING_TOP,     // Punto fijo: (57.64, 85.06)
        RED_AUDIENCE_BOTTOM, // Punto fijo: (57.44, 56.73)
        BLUE_SCORING_TOP,    // Punto fijo: (84.63, 81.23)
        BLUE_AUDIENCE_BOTTOM // Punto fijo: (84.82, 52.52)
    }

    private final ClusterType type;

    public AprilTagCluster(ClusterType type) {
        this.type = type;
    }

    public ClusterType getType() {
        return type;
    }

    public int[] getTagIds() {
        switch (type) {
            case RED_SCORING_TOP:
                return new int[]{33, 32, 31, 30};
            case RED_AUDIENCE_BOTTOM:
                return new int[]{34, 35, 36, 37};
            case BLUE_SCORING_TOP:
                return new int[]{45, 44, 43, 42};
            case BLUE_AUDIENCE_BOTTOM:
            default:
                return new int[]{38, 39, 40, 41};
        }
    }

    public boolean containsTag(int id) {
        for (int tagId : getTagIds()) {
            if (tagId == id) return true;
        }
        return false;
    }

    public double[] getTagCoords(int id) {
        switch (id) {
            case 33: return new double[]{TAG33_X, TAG33_Y};
            case 32: return new double[]{TAG32_X, TAG32_Y};
            case 31: return new double[]{TAG31_X, TAG31_Y};
            case 30: return new double[]{TAG30_X, TAG30_Y};
            case 34: return new double[]{TAG34_X, TAG34_Y};
            case 35: return new double[]{TAG35_X, TAG35_Y};
            case 36: return new double[]{TAG36_X, TAG36_Y};
            case 37: return new double[]{TAG37_X, TAG37_Y};
            case 45: return new double[]{TAG45_X, TAG45_Y};
            case 44: return new double[]{TAG44_X, TAG44_Y};
            case 43: return new double[]{TAG43_X, TAG43_Y};
            case 42: return new double[]{TAG42_X, TAG42_Y};
            case 38: return new double[]{TAG38_X, TAG38_Y};
            case 39: return new double[]{TAG39_X, TAG39_Y};
            case 40: return new double[]{TAG40_X, TAG40_Y};
            case 41: return new double[]{TAG41_X, TAG41_Y};
            default: return null;
        }
    }

    /**
     * Devuelve directamente el punto fijo calibrado (X, Y) sin promediar tags.
     */
    public double[] getClusterCenter() {
        switch (type) {
            case RED_SCORING_TOP:
                return new double[]{RED_TOP_FIXED_X, RED_TOP_FIXED_Y};
            case RED_AUDIENCE_BOTTOM:
                return new double[]{RED_BOTTOM_FIXED_X, RED_BOTTOM_FIXED_Y};
            case BLUE_SCORING_TOP:
                return new double[]{BLUE_TOP_FIXED_X, BLUE_TOP_FIXED_Y};
            case BLUE_AUDIENCE_BOTTOM:
            default:
                return new double[]{BLUE_BOTTOM_FIXED_X, BLUE_BOTTOM_FIXED_Y};
        }
    }

    public String getShortName() {
        switch (type) {
            case RED_SCORING_TOP:
                return String.format("ROJO_ARRIBA (%.2f, %.2f)", RED_TOP_FIXED_X, RED_TOP_FIXED_Y);
            case RED_AUDIENCE_BOTTOM:
                return String.format("ROJO_ABAJO (%.2f, %.2f)", RED_BOTTOM_FIXED_X, RED_BOTTOM_FIXED_Y);
            case BLUE_SCORING_TOP:
                return String.format("AZUL_ARRIBA (%.2f, %.2f)", BLUE_TOP_FIXED_X, BLUE_TOP_FIXED_Y);
            case BLUE_AUDIENCE_BOTTOM:
            default:
                return String.format("AZUL_ABAJO (%.2f, %.2f)", BLUE_BOTTOM_FIXED_X, BLUE_BOTTOM_FIXED_Y);
        }
    }
}
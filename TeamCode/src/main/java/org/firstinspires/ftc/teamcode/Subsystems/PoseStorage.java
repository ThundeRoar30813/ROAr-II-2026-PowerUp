package org.firstinspires.ftc.teamcode.Subsystems;

public class PoseStorage {
    public static double autoEndX = Double.NaN;
    public static double autoEndY = Double.NaN;
    public static double autoEndHeadingDeg = Double.NaN;
    public static boolean hasAutoPose = false;

    public static void savePose(double x, double y, double headingDeg) {
        if (Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(headingDeg)) {
            autoEndX = x;
            autoEndY = y;
            autoEndHeadingDeg = headingDeg;
            hasAutoPose = true;
        }
    }

    public static void clear() {
        autoEndX = Double.NaN;
        autoEndY = Double.NaN;
        autoEndHeadingDeg = Double.NaN;
        hasAutoPose = false;
    }
}
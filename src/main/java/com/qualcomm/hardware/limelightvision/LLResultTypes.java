package com.qualcomm.hardware.limelightvision;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Shim of LLResultTypes. Only DetectorResult is functional; the other result types
 * exist so code that mentions them compiles, and are always empty in the sim.
 */
public class LLResultTypes {
    private LLResultTypes() {}

    public static class DetectorResult {
        private final String className;
        private final int classId;
        private final double confidence;
        private final double targetArea;
        private final double targetXPixels, targetYPixels;
        private final double targetXDegrees, targetYDegrees;
        private final double targetXDegreesNoCrosshair, targetYDegreesNoCrosshair;
        private final List<List<Double>> targetCorners;

        public DetectorResult(String className, int classId, double confidence, double targetArea,
                              double targetXPixels, double targetYPixels,
                              double targetXDegrees, double targetYDegrees,
                              double targetXDegreesNoCrosshair, double targetYDegreesNoCrosshair,
                              List<List<Double>> targetCorners) {
            this.className = className; this.classId = classId; this.confidence = confidence;
            this.targetArea = targetArea;
            this.targetXPixels = targetXPixels; this.targetYPixels = targetYPixels;
            this.targetXDegrees = targetXDegrees; this.targetYDegrees = targetYDegrees;
            this.targetXDegreesNoCrosshair = targetXDegreesNoCrosshair;
            this.targetYDegreesNoCrosshair = targetYDegreesNoCrosshair;
            List<List<Double>> c = new ArrayList<>();
            for (List<Double> p : targetCorners) c.add(Collections.unmodifiableList(new ArrayList<>(p)));
            this.targetCorners = Collections.unmodifiableList(c);
        }

        public String getClassName() { return className; }
        public int getClassId() { return classId; }
        public double getConfidence() { return confidence; }
        public double getTargetArea() { return targetArea; }
        public double getTargetXPixels() { return targetXPixels; }
        public double getTargetYPixels() { return targetYPixels; }
        public double getTargetXDegrees() { return targetXDegrees; }
        public double getTargetYDegrees() { return targetYDegrees; }
        public double getTargetXDegreesNoCrosshair() { return targetXDegreesNoCrosshair; }
        public double getTargetYDegreesNoCrosshair() { return targetYDegreesNoCrosshair; }
        public List<List<Double>> getTargetCorners() { return targetCorners; }

        @Override public String toString() {
            return String.format("Detector[%s id=%d conf=%.2f tx=%.2f ty=%.2f ta=%.3f]",
                    className, classId, confidence, targetXDegrees, targetYDegrees, targetArea);
        }
    }

    public static class BarcodeResult {}
    public static class ClassifierResult {}
    public static class FiducialResult {}
    public static class ColorResult {}
    public static class CalibrationResult {}
}

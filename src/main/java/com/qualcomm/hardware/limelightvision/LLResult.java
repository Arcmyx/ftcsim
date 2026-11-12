package com.qualcomm.hardware.limelightvision;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

/** Shim of LLResult. Built by the sim camera instead of being parsed from JSON. */
public class LLResult {
    private final boolean valid;
    private final double tx, ty, ta, txnc, tync;
    private final int pipelineIndex;
    private final String pipelineType;
    private final double captureLatency, targetingLatency, timestamp, parseLatency;
    private long controlHubTimeStamp;
    private final List<LLResultTypes.DetectorResult> detectorResults;

    public LLResult(boolean valid, double tx, double ty, double ta, double txnc, double tync,
                    int pipelineIndex, String pipelineType,
                    double captureLatency, double targetingLatency, double timestamp,
                    long controlHubTimeStampMs, List<LLResultTypes.DetectorResult> detectors) {
        this.valid = valid; this.tx = tx; this.ty = ty; this.ta = ta; this.txnc = txnc; this.tync = tync;
        this.pipelineIndex = pipelineIndex; this.pipelineType = pipelineType;
        this.captureLatency = captureLatency; this.targetingLatency = targetingLatency;
        this.timestamp = timestamp; this.parseLatency = 0.0;
        this.controlHubTimeStamp = controlHubTimeStampMs;
        this.detectorResults = Collections.unmodifiableList(new ArrayList<>(detectors));
    }

    public List<LLResultTypes.DetectorResult> getDetectorResults() { return detectorResults; }
    public List<LLResultTypes.BarcodeResult> getBarcodeResults() { return Collections.emptyList(); }
    public List<LLResultTypes.ClassifierResult> getClassifierResults() { return Collections.emptyList(); }
    public List<LLResultTypes.FiducialResult> getFiducialResults() { return Collections.emptyList(); }
    public List<LLResultTypes.ColorResult> getColorResults() { return Collections.emptyList(); }

    public double getParseLatency() { return parseLatency; }
    public long getControlHubTimeStamp() { return controlHubTimeStamp; }
    public void setControlHubTimeStamp(long timestampMs) { this.controlHubTimeStamp = timestampMs; }
    public long getControlHubTimeStampNanos() { return controlHubTimeStamp * 1_000_000L; }

    /** Milliseconds since the Control Hub received this result (unit assumed; verify on hardware). */
    public long getStaleness() { return System.currentTimeMillis() - controlHubTimeStamp; }

    public double getFocusMetric() { return 0.0; }
    public Pose3D getBotpose() { return new Pose3D(); }
    public Pose3D getBotpose_MT2() { return new Pose3D(); }
    public double[] getStddevMt1() { return new double[6]; }
    public double[] getStddevMt2() { return new double[6]; }
    public int getBotposeTagCount() { return 0; }
    public double getBotposeSpan() { return 0.0; }
    public double getBotposeAvgDist() { return 0.0; }
    public double getBotposeAvgArea() { return 0.0; }
    public double[] getPythonOutput() { return new double[0]; }
    public double getCaptureLatency() { return captureLatency; }
    public String getPipelineType() { return pipelineType; }
    public double getTx() { return tx; }
    public double getTy() { return ty; }
    public double getTxNC() { return txnc; }
    public double getTyNC() { return tync; }
    public double getTa() { return ta; }
    public int getPipelineIndex() { return pipelineIndex; }
    public double getTargetingLatency() { return targetingLatency; }
    public double getTimestamp() { return timestamp; }
    public boolean isValid() { return valid; }

    @Override public String toString() {
        return String.format("LLResult[valid=%b pipe=%d tx=%.2f ty=%.2f ta=%.3f detections=%d]",
                valid, pipelineIndex, tx, ty, ta, detectorResults.size());
    }
}

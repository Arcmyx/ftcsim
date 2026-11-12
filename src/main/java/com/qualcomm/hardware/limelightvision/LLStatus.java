package com.qualcomm.hardware.limelightvision;

import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;

/** Shim of LLStatus. cpu/ram/temp are reported as 0 (not simulated). */
public class LLStatus {
    private Quaternion cameraQuat = new Quaternion();
    private int cid, hwType, pipeImgCount, pipelineIndex, snapshotMode;
    private double cpu, finalYaw, fps, ram, temp;
    private String name = "", pipelineType = "";

    public LLStatus() {}

    public LLStatus(String name, int pipelineIndex, String pipelineType, double fps) {
        this.name = name; this.pipelineIndex = pipelineIndex; this.pipelineType = pipelineType; this.fps = fps;
    }

    public Quaternion getCameraQuat() { return cameraQuat; }
    public int getCid() { return cid; }
    public double getCpu() { return cpu; }
    public double getFinalYaw() { return finalYaw; }
    public double getFps() { return fps; }
    public int getHwType() { return hwType; }
    public String getName() { return name; }
    public int getPipeImgCount() { return pipeImgCount; }
    public int getPipelineIndex() { return pipelineIndex; }
    public String getPipelineType() { return pipelineType; }
    public double getRam() { return ram; }
    public int getSnapshotMode() { return snapshotMode; }
    public double getTemp() { return temp; }

    @Override public String toString() {
        return String.format("LLStatus[name=%s pipe=%d type=%s fps=%.1f]", name, pipelineIndex, pipelineType, fps);
    }
}

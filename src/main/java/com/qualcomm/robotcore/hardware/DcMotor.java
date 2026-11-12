package com.qualcomm.robotcore.hardware;

/** Shim of the FTC SDK DcMotor. */
public interface DcMotor extends DcMotorSimple {
    enum RunMode {
        RUN_WITHOUT_ENCODER, RUN_USING_ENCODER, RUN_TO_POSITION, STOP_AND_RESET_ENCODER;

        public boolean isPIDMode() {
            return this == RUN_USING_ENCODER || this == RUN_TO_POSITION;
        }
    }

    enum ZeroPowerBehavior { UNKNOWN, BRAKE, FLOAT }

    void setMode(RunMode mode);
    RunMode getMode();
    void setZeroPowerBehavior(ZeroPowerBehavior behavior);
    ZeroPowerBehavior getZeroPowerBehavior();
    int getCurrentPosition();
    void setTargetPosition(int position);
    int getTargetPosition();
    boolean isBusy();
}

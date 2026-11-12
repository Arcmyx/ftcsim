package com.qualcomm.robotcore.hardware;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/** Shim of the FTC SDK DcMotorEx (subset). Extend as your code needs more. */
public interface DcMotorEx extends DcMotor {
    default double getCurrent(CurrentUnit unit) { return 0.0; }
}
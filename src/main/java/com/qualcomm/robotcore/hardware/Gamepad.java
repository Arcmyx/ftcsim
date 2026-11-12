package com.qualcomm.robotcore.hardware;

/**
 * Shim of the FTC SDK Gamepad (fields only). Written by the sim input layer,
 * read by the OpMode thread. SDK convention: stick up = -1 on *_stick_y.
 */
public class Gamepad {
    public volatile float left_stick_x, left_stick_y, right_stick_x, right_stick_y;
    public volatile float left_trigger, right_trigger;
    public volatile boolean dpad_up, dpad_down, dpad_left, dpad_right;
    public volatile boolean a, b, x, y;
    public volatile boolean left_bumper, right_bumper;
    public volatile boolean left_stick_button, right_stick_button;
    public volatile boolean start, back, guide;
}

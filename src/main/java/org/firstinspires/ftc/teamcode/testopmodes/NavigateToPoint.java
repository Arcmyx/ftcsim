package org.firstinspires.ftc.teamcode.testopmodes;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.autonomous.tuning.Constants;

@Autonomous(name = "NavigateToPoint")
public class NavigateToPoint extends LinearOpMode {
    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);
        Pose start = new Pose(72, 24, Math.PI / 2);
        Pose end = new Pose(12, 48, Math.PI / 2);
        follower.setPose(start);
        Path path = Paths.line(start, end).linear(start, end);

        telemetry.addData("Status", "ready");
        telemetry.update();
        waitForStart();
        boolean currentButtonStateA = false;
        boolean previousButtonStateA = false;
        boolean currentButtonStateL = false;
        boolean previousButtonStateL = false;
        boolean currentButtonStateR = false;
        boolean previousButtonStateR = false;
        boolean currentButtonStateU = false;
        boolean previousButtonStateU = false;
        boolean currentButtonStateD = false;
        boolean previousButtonStateD = false;
        follower.follow(path);
        boolean wasPressedA = false;
        boolean wasPressedL = false;
        boolean wasPressedR = false;
        boolean wasPressedU = false;
        boolean wasPressedD = false;
        int coolCounter = 0;
        double xPos = 0;
        double yPos = 0; // Origin bottom-left
        while (opModeIsActive()) {

            currentButtonStateA = gamepad1.a;
            currentButtonStateL = gamepad1.dpad_left;
            currentButtonStateR = gamepad1.dpad_right;
            currentButtonStateU = gamepad1.dpad_up;
            currentButtonStateD = gamepad1.dpad_down;
            follower.update();
            Pose p = follower.pose();
            wasPressedA = currentButtonStateA && !previousButtonStateA;
            wasPressedL = currentButtonStateL && !previousButtonStateL;
            wasPressedR = currentButtonStateR && !previousButtonStateR;
            wasPressedU = currentButtonStateU && !previousButtonStateU;
            wasPressedD = currentButtonStateD && !previousButtonStateD;
            if(wasPressedL) {
                xPos -= 6;
            }
            if(wasPressedR) {
                xPos += 6;
            }
            if(wasPressedD) {
                yPos -= 6;
            }
            if(wasPressedU) {
                yPos += 6;
            }
            xPos = Math.min(Math.max(xPos, 0), 144);
            yPos = Math.min(Math.max(yPos, 0), 144);
            if(wasPressedA) {
                coolCounter = 0;
                Pose currentPose = follower.pose();
                // Pose targetPose = new Pose((min + (Math.random() * (max - min + 1))), (min + (Math.random() * (max - min + 1))), currentPose.heading());
                Pose targetPose = new Pose(xPos, yPos, currentPose.heading());
                Path movingPath = Paths.line(currentPose, targetPose).tangent();
                follower.follow(movingPath);
            }
            coolCounter++;
            previousButtonStateA = currentButtonStateA;
            previousButtonStateL = currentButtonStateL;
            previousButtonStateR = currentButtonStateR;
            previousButtonStateU = currentButtonStateU;
            previousButtonStateD = currentButtonStateD;
            telemetry.addData("x", xPos);
            telemetry.addData("y", yPos);
            telemetry.addData("cool", coolCounter);
            telemetry.addData("mode", follower.mode());
            telemetry.addData("pose", "%.1f, %.1f, %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("busy", follower.isBusy());
            telemetry.update();
        }
    }
}
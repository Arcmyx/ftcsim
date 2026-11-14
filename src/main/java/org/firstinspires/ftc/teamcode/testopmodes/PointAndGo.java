package org.firstinspires.ftc.teamcode.testopmodes;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.autonomous.tuning.Constants;

@Autonomous(name = "PointAndGo")
public class PointAndGo extends LinearOpMode {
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
        follower.follow(path);
        boolean wasPressedA = false;
        boolean wasPressedL = false;
        boolean wasPressedR = false;
        int coolCounter = 0;
        int min = 0;
        double max = 141.5;
        double angle = 0;
        double distance = 50;
        while (opModeIsActive()) {

            currentButtonStateA = gamepad1.a;
            currentButtonStateL = gamepad1.dpad_left;
            currentButtonStateR = gamepad1.dpad_right;
            follower.update();
            Pose p = follower.pose();
            wasPressedA = currentButtonStateA && !previousButtonStateA;
            wasPressedL = currentButtonStateL && !previousButtonStateL;
            wasPressedR = currentButtonStateR && !previousButtonStateR;
            if(wasPressedL) {
                angle -= Math.PI / 10;
            }
            if(wasPressedR) {
                angle += Math.PI / 10;
            }
            double xDistance = distance * Math.sin(angle);
            double yDistance = distance * Math.cos(angle);
            if(wasPressedA) {
                coolCounter = 0;
                Pose currentPose = follower.pose();
                // Pose targetPose = new Pose((min + (Math.random() * (max - min + 1))), (min + (Math.random() * (max - min + 1))), currentPose.heading());
                Pose targetPose = new Pose(currentPose.x() + xDistance, currentPose.y() + yDistance, currentPose.heading());
                Path movingPath = Paths.line(currentPose, targetPose).tangent();
                follower.follow(movingPath);
            }
            coolCounter++;
            previousButtonStateA = currentButtonStateA;
            previousButtonStateL = currentButtonStateL;
            previousButtonStateR = currentButtonStateR;
            telemetry.addData("angle", angle);
            telemetry.addData("distance", distance);
            telemetry.addData("xDistance", xDistance);
            telemetry.addData("yDistance", yDistance);
            telemetry.addData("cool", coolCounter);
            telemetry.addData("mode", follower.mode());
            telemetry.addData("pose", "%.1f, %.1f, %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("busy", follower.isBusy());
            telemetry.update();
        }
    }
}
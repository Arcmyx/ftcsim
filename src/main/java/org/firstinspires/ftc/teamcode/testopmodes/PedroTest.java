package org.firstinspires.ftc.teamcode.testopmodes;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.autonomous.tuning.Constants;

@Autonomous(name = "PedroTest")
public class PedroTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);
        Pose start = new Pose(72, 24, Math.PI / 2);
        Pose end = new Pose(12, 48, Math.PI);
        follower.setPose(start);
        Path path = Paths.line(start, end).linear(start, end);

        telemetry.addData("Status", "ready");
        telemetry.update();
        waitForStart();

        follower.follow(path);
        while (opModeIsActive()) {
            follower.update();
            Pose p = follower.pose();
            telemetry.addData("mode", follower.mode());
            telemetry.addData("pose", "%.1f, %.1f, %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("busy", follower.isBusy());
            telemetry.update();
        }
    }
}
package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import java.util.ArrayList;

@TeleOp(name = "CV Test")
public class CVTest extends LinearOpMode {
    private CVPathGen pather;
    private Follower follower;
    public static boolean isRed = true;
    ArrayList<Pose> allBalls = new ArrayList<>();

    @Override
    public void runOpMode() throws InterruptedException {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(35, 8.5, Math.toRadians(90)));
        follower.update();
        pather = new CVPathGen(hardwareMap, follower, isRed, telemetry);

        DcMotor intake1 = hardwareMap.get(DcMotor.class, "intakeMotor");
        DcMotor intake2 = hardwareMap.get(DcMotor.class, "intakeMotor2");
        boolean collecting = false;

        waitForStart();
        while (opModeIsActive()) {
            follower.update();
            allBalls = pather.getBalls(false);

            if (gamepad1.aWasPressed()) {
                Path path = pather.pathGen();
                if (path != null) {
                    follower.follow(path);
                    intake1.setPower(-0.7);
                    intake2.setPower(-0.7);
                    collecting = true;
                }
            }

            if (follower.isBusy() && follower.atParametricEnd()) {
                follower.stop();
            }

            if (collecting && !follower.isBusy()) {
                intake1.setPower(0);
                intake2.setPower(0);
                collecting = false;
            }

            if (gamepad1.bWasPressed()) {
                follower.stop();
                intake1.setPower(0);
                intake2.setPower(0);
                collecting = false;
            }

            for (Pose ball : allBalls) {
                telemetry.addLine("(" + ball.x() + ", " + ball.y() + ")");
            }
            telemetry.addData("Balls seen", allBalls.size());
            telemetry.addData("Collecting", collecting);
            telemetry.addData("Robot X", follower.pose().x());
            telemetry.addData("Robot Y", follower.pose().y());
            telemetry.addData("Remaining", follower.remainingDistance());
            telemetry.addData("Dist to endpoint", follower.distanceToEndpoint());
            telemetry.addData("Completion", follower.completion());
            telemetry.update();
        }

        intake1.setPower(0);
        intake2.setPower(0);
    }
}
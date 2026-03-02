package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Neural Adaptive TeleOp", group = "Tuning")
public class AdaptiveTeleOp extends OpMode {
    private AdaptiveFollower robot;

    @Override
    public void init() {
        robot = new AdaptiveFollower(hardwareMap);
        telemetry.addData("Status", "Neural Adaptation Initialized");
    }

    @Override
    public void start() {
        robot.follower.startTeleopDrive();
    }

    @Override
    public void loop() {
        // Standard Field-Centric Control
        robot.follower.setTeleOpDrive(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                false
        );

        robot.update();

        telemetry.addData("Live P", "%.4f", robot.follower.constants.coefficientsTranslationalPIDF.P);
        telemetry.addData("Live D", "%.4f", robot.follower.constants.coefficientsTranslationalPIDF.D);
        telemetry.addData("Tracking Error", "%.2f inches", robot.follower.getTranslationalError().getMagnitude());
        telemetry.update();
    }
}
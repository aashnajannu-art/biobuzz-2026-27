package org.firstinspires.ftc.teamcode.auton.vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Limelight Distance", group = "Vision")
public class LimeLightDistance extends OpMode {

    private Limelight3A limelight3A;

    private double CAMERA_HEIGHT_CM = 28;
    private double CAMERA_ANGLE = 0;
    private double GOAL_HEIGHT = 74.95;

    private double distance = 0;

    @Override
    public void init() {
        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");
        limelight3A.pipelineSwitch(0);
        limelight3A.start();
    }

    @Override
    public void loop() {
        LLResult result = limelight3A.getLatestResult();
        if (result != null && result.isValid()) {
            telemetry.addData("Valid", "Yes");
            telemetry.addData("Tx", result.getTx());
            telemetry.addData("Ty", result.getTy());
        } else {
            telemetry.addData("Valid", "No");
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (limelight3A != null) {
            limelight3A.stop();
        }
    }
}

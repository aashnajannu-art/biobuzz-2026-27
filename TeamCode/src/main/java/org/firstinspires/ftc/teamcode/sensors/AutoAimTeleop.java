package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.List;

@TeleOp(name = "Auto Aim TeleOp")
public class AutoAimTeleop extends LinearOpMode {

    // ---- Tune these ----
    static final int[] TARGET_TAG_ID = {30, 31, 32, 33, 42, 43, 44, 45};      // tag on your goal; -1 = aim at any tag
    static final double KP = 0.02;            // turn power per degree of error
    static final double MIN_TURN = 0.05;      // overcomes friction near center
    static final double MAX_TURN = 0.5;       // caps turn speed
    static final double TOLERANCE_DEG = 1.0;  // "close enough" window

    @Override
    public void runOpMode() {
        // Change names to match your Driver Station config
        DcMotor lf = hardwareMap.get(DcMotor.class, "leftFront");
        DcMotor lr = hardwareMap.get(DcMotor.class, "leftRear");
        DcMotor rf = hardwareMap.get(DcMotor.class, "rightFront");
        DcMotor rr = hardwareMap.get(DcMotor.class, "rightRear");
        lf.setDirection(DcMotorSimple.Direction.REVERSE);
        lr.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{lf, lr, rf, rr}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);   // AprilTag pipeline
        limelight.start();

        waitForStart();

        while (opModeIsActive()) {
            double drive  = -gamepad1.left_stick_y;
            double strafe =  gamepad1.left_stick_x;
            double turn   =  gamepad1.right_stick_x;

            Double tx = getTagTx(limelight);
            boolean aiming = gamepad1.right_bumper;

            if (aiming && tx != null) {
                if (Math.abs(tx) > TOLERANCE_DEG) {
                    double power = KP * tx;
                    power += Math.copySign(MIN_TURN, power);
                    turn = Math.max(-MAX_TURN, Math.min(MAX_TURN, power));
                } else {
                    turn = 0;  // locked on
                }
            }

            // Mecanum mixing
            double lfP = drive + strafe + turn;
            double lrP = drive - strafe + turn;
            double rfP = drive - strafe - turn;
            double rrP = drive + strafe - turn;
            double max = Math.max(1.0, Math.max(Math.abs(lfP),
                    Math.max(Math.abs(lrP), Math.max(Math.abs(rfP), Math.abs(rrP)))));
            lf.setPower(lfP / max);
            lr.setPower(lrP / max);
            rf.setPower(rfP / max);
            rr.setPower(rrP / max);

            telemetry.addData("Aiming", aiming);
            telemetry.addData("Tag seen", tx != null);
            telemetry.addData("tx (deg)", tx == null ? "-" : String.format("%.2f", tx));
            telemetry.addData("Locked", tx != null && Math.abs(tx) <= TOLERANCE_DEG);
            telemetry.update();
        }

        limelight.stop();
    }

    /** Horizontal angle to the target tag in degrees, or null if not visible. */
    private Double getTagTx(Limelight3A limelight) {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return null;

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        for (LLResultTypes.FiducialResult tag : tags) {
            for (int id : TARGET_TAG_ID) {
                if (id == -1 || tag.getFiducialId() == id) {
                    return tag.getTargetXDegrees();
                }
            }
        }
        return null;
    }
}


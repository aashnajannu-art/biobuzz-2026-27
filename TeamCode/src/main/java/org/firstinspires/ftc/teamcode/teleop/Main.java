package org.firstinspires.ftc.teamcode.teleop;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


import org.firstinspires.ftc.teamcode.Robot.AutoAim;
import org.firstinspires.ftc.teamcode.Robot.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.Robot.motor.Intake;
import org.firstinspires.ftc.teamcode.Robot.motor.Outtake;
import org.firstinspires.ftc.teamcode.Robot.servo.PollenServo;


@TeleOp(name = "Main", group = "Linear Opmode")
public class Main extends LinearOpMode {


    //BIOBUZZ tag clusters
    static final int[] BLUE_TAGS = {38, 39, 40, 41, 42, 43, 44, 45}; //BLUE AUDIENCE 38-41 and BLUE SCORING 42-45
    static final int[] RED_TAGS  = {30, 31, 32, 33, 34, 35, 36, 37}; //RED SCORING 30-33 and RED AUDIENCE 34-37


    private final MecanumDrivetrain drive = new MecanumDrivetrain();
    private final Intake intake = new Intake();
    private final Outtake outtake = new Outtake();
    private final PollenServo pollenServo = new PollenServo();
    private final AutoAim autoAim = new AutoAim();

    //balls fed since the outtake started spinning, so each ball gets its own power (Outtake.SHOT_POWERS)
    private int ballsFired = 0;
    private boolean wasFeeding = false;


    @Override
    public void runOpMode() throws InterruptedException {
        drive.init(hardwareMap);
        intake.init(hardwareMap);
        outtake.init(hardwareMap);
        pollenServo.init(hardwareMap);
        autoAim.init(hardwareMap, BLUE_TAGS);


        //Pick alliance during INIT:X = blue,B = red (blue and red buttons on controllers)
        boolean red = false;
        while (opModeInInit()) {
            if (gamepad1.x) red = false;
            if (gamepad1.b) red = true;
            telemetry.addLine(">>> DRIVERS: CHOOSE YOUR ALLIANCE <<<");
            telemetry.addLine("GAMEPAD 1: Press X = BLUE, B = RED");
            telemetry.addData("Alliance", red ? "RED" : "BLUE");
            telemetry.addLine();
            showControls();
            telemetry.update();
        }
        autoAim.setTargetTags(red ? RED_TAGS : BLUE_TAGS);

        while (opModeIsActive()) {
            //Drivetrain
            //left stick=drive/strafe,right stick=turn
            double axial   = gamepad1.left_stick_y;
            double lateral = -gamepad1.left_stick_x;
            double yaw     = gamepad1.right_stick_x;


            //Auto aim
            //Gamepad 2 holds right bumper to turn toward the alliance tag (driver keeps drive/strafe)
            //If no tag is seen, the driver keeps normal turning
            autoAim.update();
            if (gamepad2.right_bumper && autoAim.hasTarget()) {
                yaw = autoAim.getTurnPower();
            }


            drive.drive(axial, lateral, yaw);


            //Gamepad 1 RIGHT TRIGGER = intake with the latch held down
            //Gamepad 2 RIGHT TRIGGER = intake, does not touch the latch
            boolean gp1Intake = gamepad1.right_trigger > 0.05;
            boolean gp2Intake = gamepad2.right_trigger > 0.05;


            //Gamepad 2 has a separate button for each part of shooting:
            //LEFT TRIGGER = spin the outtake, A = latch up, RIGHT TRIGGER = intake (feeds balls when the latch is up)

            //Outtake (gamepad 2 holds LEFT TRIGGER)
            //"At speed" = the outtake has been spinning for Outtake.SPINUP_SEC (no encoder); shown on telemetry
            //Each ball gets its own power (Outtake.SHOT_POWERS) so the first one doesn't overshoot
            if (gamepad2.left_trigger > 0.05) {
                outtake.run(Outtake.shotPower(ballsFired));
            } else {
                outtake.stop();
                ballsFired = 0;
            }

            //Latch (pollen gate)
            //Down by default. Up only while gamepad 2 holds A.
            //Gamepad 1 RIGHT TRIGGER always keeps it down
            boolean latchOpen = gamepad2.a && !gp1Intake;
            if (latchOpen) {
                pollenServo.open();
            } else {
                pollenServo.block();
            }

            //Feeding = gamepad 2 intake while the latch is up (runs both intake motors so balls go into the outtake)
            //Each new press counts as one ball, so the outtake switches to the next ball's power
            boolean feeding = gp2Intake && latchOpen;
            if (wasFeeding && !feeding && outtake.isAtSpeed()) {
                ballsFired++;
            }
            wasFeeding = feeding;


            //Intake
            //Either gamepad LB = reverse (push balls out)
            //Intaking with the latch down only runs the first motor; both motors run when gamepad 2 feeds with the latch up
            String intakeState;
            if (gamepad1.left_bumper || gamepad2.left_bumper) {
                intake.goBackward();
                intakeState = "REVERSE";
            } else if (feeding) {
                intake.goForward();
                intakeState = "FEEDING";
            } else if (gp1Intake || gp2Intake) {
                intake.runFirstOnly();
                intakeState = "IN";
            } else {
                intake.stop();
                intakeState = "OFF";
            }


            telemetry.addData("Intake", intakeState);
            telemetry.addData("Outtake spin-up", "%.1f / %.1f s", outtake.getSpinUpSeconds(), Outtake.SPINUP_SEC);
            telemetry.addData("Next ball", "#%d at power %.2f", ballsFired + 1, Outtake.shotPower(ballsFired));
            telemetry.addData("Battery", "%.2f V", outtake.getBatteryVoltage());
            telemetry.addData("Outtake at speed", outtake.isAtSpeed());
            telemetry.addData("Latch", latchOpen ? "OPEN" : "DOWN");
            telemetry.addData("Limelight", autoAim.isConnected() ? "connected" : "NOT FOUND");
            telemetry.addData("Tag seen", autoAim.hasTarget() ? "ID " + autoAim.getTagId() : "none");
            telemetry.addData("Tag offset (deg)", autoAim.hasTarget() ? String.format("%.1f", autoAim.getTx()) : "-");
            telemetry.addData("Locked", autoAim.isAimed());
            telemetry.addLine();
            showControls();
            telemetry.update();
        }


        drive.drive(0, 0, 0);
        intake.stop();
        outtake.stop();
        pollenServo.block();
        autoAim.stop();
    }


    //control list shown on telemetry during both init and the match
    private void showControls() {
        telemetry.addLine("GAMEPAD 1: Left stick = drive/strafe, right stick = turn");
        telemetry.addLine("GAMEPAD 2: Hold RIGHT BUMPER = auto aim");
        telemetry.addLine("GAMEPAD 2: Hold LEFT TRIGGER = spin outtake");
        telemetry.addLine("GAMEPAD 2: Hold A = latch up");
        telemetry.addLine("GAMEPAD 2: Hold RIGHT TRIGGER = intake (feeds into outtake while latch is up)");
        telemetry.addLine("GAMEPAD 1: Hold RIGHT TRIGGER = intake, first motor only (latch stays down)");
        telemetry.addLine("EITHER GAMEPAD: Hold LEFT BUMPER = reverse intake (balls out)");
    }
}

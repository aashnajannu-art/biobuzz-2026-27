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
    static final int[] BLUE_TAGS = {43, 44,39, 40}; //BLUE AUDIENCE 38-41 and BLUE SCORING 42-45
    static final int[] RED_TAGS  = {31, 32,35,36}; //RED SCORING 30-33 and RED AUDIENCE 34-37


    private final MecanumDrivetrain drive = new MecanumDrivetrain();
    private final Intake intake = new Intake();
    private final Outtake outtake = new Outtake();
    private final PollenServo pollenServo = new PollenServo();
    private final AutoAim autoAim = new AutoAim();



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

        boolean lastDpadUp = false, lastDpadDown = false, lastDpadLeft = false, lastDpadRight = false;
        boolean lastY = false, lastX = false;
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
            //PID holds Outtake.TARGET_RPM (run() is called every loop so the PID keeps updating);
            //"at speed" (on telemetry) = within Outtake.AT_SPEED_TOLERANCE_RPM of the target
            //Gamepad 2 DPAD UP/DOWN = raise/lower the target RPM by 300 (for tuning; resets when the code restarts)
            if (gamepad2.dpad_up && !lastDpadUp) outtake.changeTargetRpm(Outtake.RPM_STEP);
            if (gamepad2.dpad_down && !lastDpadDown) outtake.changeTargetRpm(-Outtake.RPM_STEP);
            lastDpadUp = gamepad2.dpad_up;
            lastDpadDown = gamepad2.dpad_down;
            //Gamepad 2 Y/X = fine adjust the target RPM by +/- 25
            if (gamepad2.y && !lastY) outtake.changeTargetRpm(Outtake.FINE_RPM_STEP);
            if (gamepad2.x && !lastX) outtake.changeTargetRpm(-Outtake.FINE_RPM_STEP);
            lastY = gamepad2.y;
            lastX = gamepad2.x;
            //Gamepad 2 DPAD RIGHT/LEFT = more/less extra RPM for balls 1 and 2 (resets when the code restarts)
            if (gamepad2.dpad_right && !lastDpadRight) outtake.changeFirstShotsOffset(Outtake.FIRST_SHOTS_STEP);
            if (gamepad2.dpad_left && !lastDpadLeft) outtake.changeFirstShotsOffset(-Outtake.FIRST_SHOTS_STEP);
            lastDpadRight = gamepad2.dpad_right;
            lastDpadLeft = gamepad2.dpad_left;

            if (gamepad2.left_trigger > 0.05) {
                outtake.run();
            } else {
                outtake.stop();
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
            boolean feeding = gp2Intake && latchOpen;


            //Intake
            //Either gamepad LB = reverse (push balls out)
            //Gamepad 1 RIGHT TRIGGER runs both sets of rollers (latch stays down)
            //Gamepad 2 intaking with the latch down only runs the first motor; both run when it feeds with the latch up
            String intakeState;
            if (gamepad1.left_bumper || gamepad2.left_bumper) {
                intake.goBackward();
                intakeState = "REVERSE";
            } else if (feeding && !outtake.isRunning()) {
                //latch up but the outtake isn't spinning: no wheel speed to wait for, just run the intake
                intake.goForward();
                intakeState = "IN (latch up, outtake off)";
            } else if (feeding && outtake.shouldBackOff()) {
                //a ball just went through: pull the next one back off the wheel so it can't go in while it's slow
                intake.backOff();
                intakeState = "BACKING OFF";
            } else if (feeding && outtake.isReadyToFeed()) {
                intake.feed();
                intakeState = "FEEDING";
            } else if (feeding) {
                //wheel is still recovering from the last ball: hold the next one back so every shot is the same speed
                intake.stop();
                intakeState = String.format("WAITING FOR WHEEL (%.0f / %.0f RPM)", outtake.getRpm(), outtake.getTargetRpm());
            } else if (gp2Intake) {
                intake.goForward();
                intakeState = "IN (both rollers)";
            } else if (gp1Intake) {
                intake.runFirstOnly();
                intakeState = "IN";
            } else {
                intake.stop();
                intakeState = "OFF";
            }


            telemetry.addData("Outtake RPM", "%.0f / %.0f", outtake.getRpm(), outtake.getTargetRpm());
            telemetry.addData("Target RPM (gp2 dpad up/down 300, Y/X 25)", "%.0f", Outtake.TARGET_RPM);
            telemetry.addData("Balls 1-2 extra RPM (gp2 dpad left/right)", "%+.0f", outtake.getFirstShotsOffset());
            telemetry.addData("Battery RPM adjust", "%+.0f", outtake.getBatteryRpmOffset());
            telemetry.addData("Outtake power", "%.2f (I term %.2f)", outtake.getPower(), outtake.getIntegralPower());
            telemetry.addData("Shots (RPM each ball left at)", "%d: %s", outtake.getShotCount(), outtake.getShotLog());
            if (outtake.isStuckOffTarget()) {
                telemetry.addLine("!! WHEEL CAN'T REACH TARGET RPM - lower the target or check the wheel !!");
            }
            if (outtake.hasEncoderFault()) {
                telemetry.addLine("!! OUTTAKE ENCODER NOT READING - check the encoder cable !!");
            }
            telemetry.addData("Intake", intakeState);
            telemetry.addData("Battery", "%.2f V", outtake.getBatteryVoltage());
            if (outtake.isBatteryLow()) {
                telemetry.addLine("!! BATTERY LOW - shots may fall short, swap the battery !!");
            }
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
        telemetry.addLine("GAMEPAD 2: DPAD UP/DOWN = outtake target RPM +/- 300");
        telemetry.addLine("GAMEPAD 2: Y/X = outtake target RPM +/- 25 (fine)");
        telemetry.addLine("GAMEPAD 2: DPAD RIGHT/LEFT = balls 1-2 extra RPM +/- 25");
        telemetry.addLine("GAMEPAD 2: Hold A = latch up");
        telemetry.addLine("GAMEPAD 2: Hold RIGHT TRIGGER = intake (feeds into outtake while latch is up)");
        telemetry.addLine("GAMEPAD 1: Hold RIGHT TRIGGER = intake, both rollers (latch stays down)");
        telemetry.addLine("EITHER GAMEPAD: Hold LEFT BUMPER = reverse intake (balls out)");
    }
}

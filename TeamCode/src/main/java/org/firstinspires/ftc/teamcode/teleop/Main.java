package org.firstinspires.ftc.teamcode.teleop;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;


import org.firstinspires.ftc.teamcode.Robot.AutoAim;
import org.firstinspires.ftc.teamcode.Robot.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.Robot.Shooter;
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

    //shooting sequence state (timing is in Robot/Shooter.java, shared with the autos)
    private boolean shooterReady = false;
    private final ElapsedTime latchTimer = new ElapsedTime();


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


            //Outtake / shooting sequence (gamepad 2 holds LEFT TRIGGER)
            //1. spin the outtake up  2. once it is at full speed, open the latch
            //3. only after the latch has had time to open, run the feed rollers (intake2)
            //"At speed" = the outtake has been spinning for Outtake.SPINUP_SEC (no encoder)
            //Once at speed it stays "ready" until the trigger is let go, so feeding doesn't stutter when a ball slows the wheel
            //Each ball gets its own power (Outtake.SHOT_POWERS) so the first one doesn't overshoot.
            //The power switches to the next ball's value right after a feed pulse, so the wheel has the pause to adjust
            int ballsFired = shooterReady ? Shooter.ballsFired(latchTimer.seconds() - Shooter.LATCH_OPEN_SEC) : 0;
            if (gamepad2.left_trigger > 0.05) {
                outtake.run(Outtake.shotPower(ballsFired));
                if (!shooterReady && outtake.isAtSpeed()) {
                    shooterReady = true;
                    latchTimer.reset();
                }
            } else {
                outtake.stop();
                shooterReady = false;
            }

            //Latch (pollen gate)
            //Down by default. Opens when the shooter is ready, or while gamepad 2 holds A.
            //Gamepad 1 RIGHT TRIGGER always keeps it down
            boolean latchOpen = (shooterReady || gamepad2.a) && !gp1Intake;
            if (latchOpen) {
                pollenServo.open();
            } else {
                pollenServo.block();
            }
            double feedTime = latchTimer.seconds() - Shooter.LATCH_OPEN_SEC;
            boolean feeding = shooterReady && latchOpen && feedTime >= 0;



            //Intake
            //Either gamepad LB = reverse (push balls out)
            //Intaking only runs the first motor; the feed rollers only run during the shooting sequence
            String intakeState;
            if (gamepad1.left_bumper || gamepad2.left_bumper) {
                intake.goBackward();
                intakeState = "REVERSE";
            } else if (feeding) {
                //Pulse the feed rollers: Shooter.FEED_ON_SEC on, Shooter.FEED_PAUSE_SEC off, repeat
                //First intake motor keeps running so the next ball is queued up
                if (Shooter.isFeedPulseOn(feedTime)) {
                    intake.goForward();
                    intakeState = "FEEDING";
                } else {
                    intake.runFirstOnly();
                    intakeState = "FEED PAUSE";
                }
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
            telemetry.addData("Shooter ready", shooterReady);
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
        telemetry.addLine("GAMEPAD 2: Hold LEFT TRIGGER = shoot (spin up -> latch opens -> feed)");
        telemetry.addLine("GAMEPAD 1: Hold RIGHT TRIGGER = intake, first motor only (latch stays down)");
        telemetry.addLine("GAMEPAD 2: Hold RIGHT TRIGGER = intake, first motor only");
        telemetry.addLine("GAMEPAD 2: Hold A = latch up");
        telemetry.addLine("EITHER GAMEPAD: Hold LEFT BUMPER = reverse intake (balls out)");
    }
}

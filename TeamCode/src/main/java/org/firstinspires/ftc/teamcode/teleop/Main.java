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


    //BIOBUZZ tag clusters: auto aim only uses the CENTER two tags of each alliance CELL (manual 9.9)
    static final int[] BLUE_TAGS = AutoAim.BLUE_TAGS; //39, 40 = blue audience CELL, 43, 44 = blue far CELL
    static final int[] RED_TAGS  = AutoAim.RED_TAGS;  //31, 32 = red far CELL, 35, 36 = red audience CELL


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


        //Pick alliance during INIT: X = blue, B = red (blue and red buttons), on EITHER gamepad.
        //The Limelight already runs here, so point the robot at your CELL and check "Aim: tags in view".
        boolean red = false;
        while (opModeInInit()) {
            if (gamepad1.x || gamepad2.x) red = false;
            if (gamepad1.b || gamepad2.b) red = true;
            autoAim.setAlliance(red);
            autoAim.update(drive.updateHeading(), drive.getX(), drive.getY());
            telemetry.addLine(">>> DRIVERS: CHOOSE YOUR ALLIANCE <<<");
            telemetry.addLine("EITHER GAMEPAD: Press X = BLUE, B = RED");
            telemetry.addData("Alliance", red ? "RED" : "BLUE");
            telemetry.addLine();
            autoAim.addTelemetry(telemetry);
            telemetry.addLine();
            showControls();
            telemetry.update();
        }
        autoAim.setAlliance(red);

        boolean lastRpmUp = false, lastRpmDown = false;
        boolean wasAimed = false;
        while (opModeIsActive()) {
            //Drivetrain
            //left stick=drive/strafe,right stick=turn
            double axial   = gamepad1.left_stick_y;
            double lateral = -gamepad1.left_stick_x;
            double yaw     = gamepad1.right_stick_x;


            //Auto aim
            //Gamepad 1 holds right bumper to turn toward the center of the alliance CELL (driver keeps drive/strafe).
            //It locks onto the CELL closest to where the robot points when the bumper is pressed.
            //If no center tag is seen, the driver keeps normal turning.
            double heading = drive.updateHeading();   //one Pinpoint read per loop, shared with drive()
            autoAim.update(heading, drive.getX(), drive.getY());
            boolean aimHeld = gamepad1.right_bumper;
            boolean aiming = aimHeld && autoAim.hasTarget();
            if (aiming) {
                yaw = autoAim.getTurnPower();
            }
            if (!aimHeld) {
                autoAim.releaseTarget();
            }
            boolean aimed = aiming && autoAim.isAimed();
            if (aimed && !wasAimed) {
                gamepad1.rumble(200);   //buzz once when locked on
            }
            wasAimed = aimed;


            //heading hold off while auto aim is turning, so the two don't fight
            drive.drive(axial, lateral, yaw, !aiming);


            //Gamepad 1 RIGHT TRIGGER = intake with the latch held down
            //Gamepad 2 RIGHT TRIGGER = intake, does not touch the latch
            boolean gp1Intake = gamepad1.right_trigger > 0.05;
            boolean gp2Intake = gamepad2.right_trigger > 0.05;


            //Gamepad 2 has a separate button for each part of shooting:
            //LEFT TRIGGER = spin the outtake, A = latch up, RIGHT TRIGGER = intake (feeds balls when the latch is up)

            //Outtake (gamepad 2 holds LEFT TRIGGER)
            //PID holds Outtake.TARGET_RPM (run() is called every loop so the PID keeps updating);
            //"at speed" (on telemetry) = within Outtake.AT_SPEED_TOLERANCE_RPM of the target
            //TUNING: Gamepad 1 DPAD UP = target RPM +25 (balls short), DPAD DOWN = target RPM -25 (balls long)
            //The D-pad does nothing else (not the latch, intake or drive). One step per press.
            //(resets when the code restarts: copy the final number into Outtake.TARGET_RPM)
            if (gamepad1.dpad_up && !lastRpmUp) outtake.changeTargetRpm(Outtake.FINE_RPM_STEP);
            if (gamepad1.dpad_down && !lastRpmDown) outtake.changeTargetRpm(-Outtake.FINE_RPM_STEP);
            lastRpmUp = gamepad1.dpad_up;
            lastRpmDown = gamepad1.dpad_down;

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
            //Gamepad 1 RIGHT TRIGGER runs only the first intake motor (first two rollers), never intake2 (latch stays down)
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
            } else if (feeding && outtake.isWheelReady()) {
                //short pause between pushes so a 2nd ball can't follow the 1st into the wheel
                intake.stop();
                intakeState = "FEEDING (pause between pushes)";
            } else if (feeding) {
                //wheel is still recovering from the last ball: hold the next one back so every shot is the same speed
                intake.stop();
                intakeState = String.format("WAITING FOR WHEEL (%.0f / %.0f RPM)", outtake.getRpm(), outtake.getTargetRpm());
            } else if (gp2Intake) {
                intake.goForward();
                intakeState = "IN (both rollers)";
            } else if (gp1Intake) {
                intake.runFirstOnly();
                intakeState = "IN (first rollers only)";
            } else {
                intake.stop();
                intakeState = "OFF";
            }


            //SHOOTER (the only lines needed for tuning)
            telemetry.addData("TARGET RPM  (gp1 dpad up +25 / down -25)", "%.0f", Outtake.TARGET_RPM);
            if (outtake.isSecondMotorFound()) {
                telemetry.addData("Wheel RPM  top / outtake2", "%.0f / %.0f", outtake.getRpm(0), outtake.getRpm(1));
            } else {
                telemetry.addData("Wheel RPM", "%.0f", outtake.getRpm());
                telemetry.addLine("!! outtake2 NOT FOUND in the robot config: only outtake_top is spinning !!");
            }
            telemetry.addData("READY TO SHOOT", outtake.isRunning() ? (outtake.isWheelReady() ? "YES" : "wait...") : "spin first (LT)");
            telemetry.addData("Shots", "%s", outtake.getShotLog());
            if (outtake.isStuckOffTarget()) {
                telemetry.addLine(String.format("!! WHEEL TOO SLOW: %.0f of %.0f RPM. Charge the battery, or press gp1 D-pad DOWN to lower the target !!",
                        outtake.getRpm(), outtake.getTargetRpm()));
            }
            if (outtake.hasEncoderFault()) {
                telemetry.addLine("!! OUTTAKE ENCODER NOT READING (" + outtake.getEncoderFaultNames() + ") - check its encoder cable !!");
            }
            telemetry.addData("Intake", intakeState);
            telemetry.addData("Battery", "%.2f V", outtake.getBatteryVoltage());
            if (outtake.isBatteryLow()) {
                telemetry.addLine("!! BATTERY LOW - shots may fall short, swap the battery !!");
            }
            telemetry.addData("Outtake at speed", outtake.isAtSpeed());
            telemetry.addData("Latch", latchOpen ? "OPEN" : "DOWN");
            autoAim.addTelemetry(telemetry);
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
        telemetry.addLine("GAMEPAD 1: DPAD UP / DOWN = outtake target RPM +25 / -25 (balls short -> up, long -> down)");
        telemetry.addLine("GAMEPAD 1: Hold RIGHT BUMPER = auto aim at the CELL center (buzzes when locked)");
        telemetry.addLine("GAMEPAD 2: Hold LEFT TRIGGER = spin outtake");
        telemetry.addLine("GAMEPAD 2: Hold A = latch up");
        telemetry.addLine("GAMEPAD 2: Hold RIGHT TRIGGER = intake (feeds into outtake while latch is up)");
        telemetry.addLine("GAMEPAD 1: Hold RIGHT TRIGGER = intake, first two rollers only (latch stays down)");
        telemetry.addLine("EITHER GAMEPAD: Hold LEFT BUMPER = reverse intake (balls out)");
    }
}

package org.firstinspires.ftc.teamcode.Robot;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Robot.motor.Intake;
import org.firstinspires.ftc.teamcode.Robot.motor.Outtake;
import org.firstinspires.ftc.teamcode.Robot.servo.PollenServo;

//Shooting sequence shared by every auto, so the timing is tuned in one place:
//1. spin the outtake up to speed  2. open the latch
//3. feed balls ONE AT A TIME: the feeder rollers only run while the wheel is back up to speed
//   (Outtake.isWheelReady) and at least Outtake.MIN_SHOT_GAP_SEC after the last shot. When a ball goes through and drags the wheel down, feeding pauses until
//   the PID brings it back, so every ball leaves at the same speed instead of 3 going out in one slow burst.
//The outtake holds Outtake.TARGET_RPM with PID, so outtake.run() is called every loop to keep the PID updated.
//
//AUTO AIM (when shoot() is given the drivetrain and AutoAim): while the wheel spins up, the robot turns toward
//the center of its CELL (the 2 center AprilTags of the tags AutoAim was set to) and keeps holding that angle
//while the balls feed. Then it turns back to the angle it had before aiming, because driveInches/strafeInches/
//turnDegrees all work from the robot's angle at the start of each move: the rest of the path stays as tuned.
//No center tag in view -> it shoots from where it is, like before.
public class Shooter {
    public static double LATCH_OPEN_SEC = 0.25;   //time for the latch servo to swing open before feeding
    public static double AUTO_FEED_SEC = 1.5;     //total time the feeder rollers actually run (pauses don't count)
    public static double AUTO_FEED_MAX_SEC = 4.0; //hard limit on the whole feeding step (including pauses)
    public static double AUTO_SPINUP_MAX_SEC = 2.5; //never wait longer than this for spin-up in auto
    public static double SETTLE_SEC = 0.15;       //wheel must stay at speed this long before the first ball

    //AUTO AIM TUNING
    public static double AIM_MAX_SEC = 2.0;       //never spend longer than this turning before shooting anyway
    public static double AIM_FIND_SEC = 0.75;     //no CELL center tag in view this long -> shoot without aiming
    public static double AIM_SETTLE_SEC = 0.2;    //must stay aimed this long before the first ball
    //turn back to the angle from before aiming once the shot is done (keeps the rest of the path as tuned)
    public static boolean TURN_BACK_AFTER_AIM = true;
    public static double TURN_BACK_POWER = 0.4;

    //auto without aiming: shoots from wherever the robot points
    public static void shoot(LinearOpMode opMode, Outtake outtake, Intake intake, PollenServo pollenServo) {
        shoot(opMode, null, null, outtake, intake, pollenServo);
    }

    //auto: aims at the CELL (if drive and autoAim are given), runs the whole sequence and returns with
    //everything stopped, the latch down and the robot back at its angle from before aiming
    public static void shoot(LinearOpMode opMode, MecanumDrivetrain drive, AutoAim autoAim,
                             Outtake outtake, Intake intake, PollenServo pollenServo) {
        boolean aimOn = drive != null && autoAim != null;
        double startHeading = 0;
        if (aimOn) {
            startHeading = drive.updateHeading();
            autoAim.releaseTarget();   //lock onto the CELL fresh from here
        }

        //spin up and wait until the wheel is at speed (and stays there briefly); turn toward the CELL meanwhile
        outtake.run();
        ElapsedTime spinUp = new ElapsedTime();
        ElapsedTime settled = new ElapsedTime();
        ElapsedTime aimedFor = new ElapsedTime();
        String aimStep = "";
        while (opMode.opModeIsActive()) {
            outtake.run();
            if (!outtake.isAtSpeed()) {
                settled.reset();
            }
            boolean wheelOk = settled.seconds() >= SETTLE_SEC || spinUp.seconds() >= AUTO_SPINUP_MAX_SEC;

            boolean aimOk = true;
            if (aimOn) {
                holdAim(drive, autoAim);
                if (!autoAim.isAimed()) {
                    aimedFor.reset();
                }
                double t = spinUp.seconds();
                if (aimedFor.seconds() >= AIM_SETTLE_SEC) {
                    aimStep = " | aimed at tag " + autoAim.getTagId();
                } else if (!autoAim.hasTarget() && t >= AIM_FIND_SEC) {
                    aimStep = " | no CELL center tag seen: shooting without aim";
                } else if (t >= AIM_MAX_SEC) {
                    aimStep = String.format(" | aim timed out (%.1f deg off)", autoAim.getTx());
                } else {
                    aimOk = false;
                    aimStep = autoAim.hasTarget()
                            ? String.format(" | aiming: %.1f deg to go", autoAim.getTx())
                            : " | looking for the CELL center tags";
                }
            }
            if (wheelOk && aimOk) {
                break;
            }
            showRpm(opMode, outtake, "spinning up" + aimStep);
            opMode.idle();
        }

        pollenServo.open();
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime loop = new ElapsedTime();
        double fedSec = 0;
        double lowestRpm = Double.MAX_VALUE;
        while (opMode.opModeIsActive() && fedSec < AUTO_FEED_SEC
                && timer.seconds() < LATCH_OPEN_SEC + AUTO_FEED_MAX_SEC) {
            double dt = loop.seconds();
            loop.reset();
            outtake.run();
            if (aimOn) {
                holdAim(drive, autoAim);   //keep pointing at the CELL while the balls go out
            }
            String step = "opening latch";
            if (timer.seconds() >= LATCH_OPEN_SEC) {
                lowestRpm = Math.min(lowestRpm, outtake.getRpm());
                if (outtake.shouldBackOff()) {
                    //a ball just went through: pull the next one back off the wheel
                    intake.backOff();
                    step = "backing off";
                } else if (outtake.isWheelReady()) {
                    //wheel is at speed: run both rollers to push the next ball in (no pulses in auto)
                    intake.feed();
                    fedSec += dt;
                    step = "feeding";
                } else {
                    //a ball just went through: hold the next ball back until the wheel recovers
                    intake.stop();
                    step = "waiting for wheel";
                }
            }
            opMode.telemetry.addData("Lowest RPM while feeding", "%.0f", lowestRpm == Double.MAX_VALUE ? 0 : lowestRpm);
            showRpm(opMode, outtake, step + aimStep);
            opMode.idle();
        }

        intake.stop();
        pollenServo.block();
        outtake.stop();

        if (aimOn) {
            drive.drive(0, 0, 0);
            if (TURN_BACK_AFTER_AIM && opMode.opModeIsActive()) {
                double turned = AngleUnit.normalizeDegrees(drive.updateHeading() - startHeading);
                if (Math.abs(turned) > MecanumDrivetrain.TURN_TOLERANCE_DEG) {
                    drive.turnDegrees(-turned, TURN_BACK_POWER, opMode);
                }
            }
            autoAim.releaseTarget();
        }
    }

    //one loop of aiming: turn toward the locked CELL center (stand still if no CELL tag is in view)
    private static void holdAim(MecanumDrivetrain drive, AutoAim autoAim) {
        double heading = drive.updateHeading();
        autoAim.update(heading, drive.getX(), drive.getY());
        double yaw = autoAim.hasTarget() ? autoAim.getTurnPower() : 0;
        drive.drive(0, 0, yaw, false);   //heading hold off: auto aim does the turning
    }

    private static void showRpm(LinearOpMode opMode, Outtake outtake, String step) {
        opMode.telemetry.addData("Shooter", step);
        if (outtake.isSecondMotorFound()) {
            opMode.telemetry.addData("Outtake RPM  top / outtake2", "%.0f / %.0f  (target %.0f)",
                    outtake.getRpm(0), outtake.getRpm(1), outtake.getTargetRpm());
            opMode.telemetry.addData("Outtake power  top / outtake2", "%.2f / %.2f", outtake.getPower(0), outtake.getPower(1));
        } else {
            opMode.telemetry.addData("Outtake RPM", "%.0f / %.0f", outtake.getRpm(), outtake.getTargetRpm());
            opMode.telemetry.addData("Outtake power", "%.2f", outtake.getPower());
            opMode.telemetry.addLine("!! outtake2 NOT FOUND in the robot config: only outtake_top is spinning !!");
        }
        opMode.telemetry.addData("Shots (RPM each ball left at)", "%d: %s", outtake.getShotCount(), outtake.getShotLog());
        if (outtake.isStuckOffTarget()) {
            opMode.telemetry.addLine(String.format("!! WHEEL TOO SLOW: %.0f of %.0f RPM - charge the battery or lower TARGET_RPM !!",
                    outtake.getRpm(), outtake.getTargetRpm()));
        }
        if (outtake.hasEncoderFault()) {
            opMode.telemetry.addLine("!! OUTTAKE ENCODER NOT READING (" + outtake.getEncoderFaultNames() + ") - check its encoder cable !!");
        }
        opMode.telemetry.update();
    }
}

package org.firstinspires.ftc.teamcode.Robot;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot.motor.Intake;
import org.firstinspires.ftc.teamcode.Robot.motor.Outtake;
import org.firstinspires.ftc.teamcode.Robot.servo.PollenServo;

//Shooting sequence shared by every auto, so the timing is tuned in one place:
//1. spin the outtake up to speed  2. open the latch
//3. feed balls ONE AT A TIME: the feeder rollers only run while the wheel is back up to speed
//   (Outtake.isWheelReady) and at least Outtake.MIN_SHOT_GAP_SEC after the last shot. When a ball goes through and drags the wheel down, feeding pauses until
//   the PID brings it back, so every ball leaves at the same speed instead of 3 going out in one slow burst.
//The outtake holds Outtake.TARGET_RPM with PID, so outtake.run() is called every loop to keep the PID updated.
public class Shooter {
    public static double LATCH_OPEN_SEC = 0.25;   //time for the latch servo to swing open before feeding
    public static double AUTO_FEED_SEC = 1.5;     //total time the feeder rollers actually run (pauses don't count)
    public static double AUTO_FEED_MAX_SEC = 4.0; //hard limit on the whole feeding step (including pauses)
    public static double AUTO_SPINUP_MAX_SEC = 2.5; //never wait longer than this for spin-up in auto
    public static double SETTLE_SEC = 0.15;       //wheel must stay at speed this long before the first ball

    //auto: runs the whole sequence and returns with everything stopped and the latch down
    public static void shoot(LinearOpMode opMode, Outtake outtake, Intake intake, PollenServo pollenServo) {
        //spin up and wait until the wheel is at speed (and stays there briefly)
        outtake.run();
        ElapsedTime spinUp = new ElapsedTime();
        ElapsedTime settled = new ElapsedTime();
        while (opMode.opModeIsActive() && spinUp.seconds() < AUTO_SPINUP_MAX_SEC) {
            outtake.run();
            if (!outtake.isAtSpeed()) {
                settled.reset();
            } else if (settled.seconds() >= SETTLE_SEC) {
                break;
            }
            showRpm(opMode, outtake, "spinning up");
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
            showRpm(opMode, outtake, step);
            opMode.idle();
        }

        intake.stop();
        pollenServo.block();
        outtake.stop();
    }

    private static void showRpm(LinearOpMode opMode, Outtake outtake, String step) {
        opMode.telemetry.addData("Shooter", step);
        opMode.telemetry.addData("Outtake RPM", "%.0f / %.0f", outtake.getRpm(), outtake.getTargetRpm());
        opMode.telemetry.addData("Outtake power", "%.2f", outtake.getPower());
        opMode.telemetry.addData("Shots (RPM each ball left at)", "%d: %s", outtake.getShotCount(), outtake.getShotLog());
        if (outtake.isStuckOffTarget()) {
            opMode.telemetry.addLine(String.format("!! WHEEL TOO SLOW: %.0f of %.0f RPM - charge the battery or lower TARGET_RPM !!",
                    outtake.getRpm(), outtake.getTargetRpm()));
        }
        if (outtake.hasEncoderFault()) {
            opMode.telemetry.addLine("!! OUTTAKE ENCODER NOT READING - check the encoder cable !!");
        }
        opMode.telemetry.update();
    }
}

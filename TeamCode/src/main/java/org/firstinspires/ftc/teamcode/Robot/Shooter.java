package org.firstinspires.ftc.teamcode.Robot;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot.motor.Intake;
import org.firstinspires.ftc.teamcode.Robot.motor.Outtake;
import org.firstinspires.ftc.teamcode.Robot.servo.PollenServo;

//Shooting sequence shared by every auto, so the timing is tuned in one place:
//1. spin the outtake up at ball 1's power  2. open the latch  3. feed one ball per short pulse,
//switching the outtake to the next ball's power (Outtake.SHOT_POWERS) during each short pause.
//From pulse CONTINUOUS_FROM_PULSE on, the feed runs nonstop until AUTO_FEED_SEC is up.
public class Shooter {
    public static double LATCH_OPEN_SEC = 0.25;   //time for the latch servo to swing open before feeding
    public static double FEED_ON_SEC = 0.09;      //feed rollers (intake2) run this long per ball...
    public static double FEED_PAUSE_SEC = 0.1;    //...then pause this long so the wheel can adjust for the next ball
    public static int CONTINUOUS_FROM_PULSE = 3;  //from this pulse on (1 = first), feed nonstop instead of pulse-and-pause
    public static double AUTO_FEED_SEC = 1.5;     //total feeding time per shot in auto
    public static double AUTO_SPINUP_MAX_SEC = 2; //never wait longer than this for spin-up in auto

    //how many balls have been fed, given seconds since feeding started
    public static int ballsFired(double feedTime) {
        if (feedTime < 0) {
            return 0;
        }
        return (int) ((feedTime + FEED_PAUSE_SEC) / (FEED_ON_SEC + FEED_PAUSE_SEC));
    }

    //true during the "on" part of a feed pulse; always true once pulse CONTINUOUS_FROM_PULSE starts
    public static boolean isFeedPulseOn(double feedTime) {
        if (feedTime < 0) {
            return false;
        }
        double cycle = FEED_ON_SEC + FEED_PAUSE_SEC;
        if (feedTime >= (CONTINUOUS_FROM_PULSE - 1) * cycle) {
            return true;
        }
        return feedTime % cycle < FEED_ON_SEC;
    }

    //auto: runs the whole sequence and returns with everything stopped and the latch down
    public static void shoot(LinearOpMode opMode, Outtake outtake, Intake intake, PollenServo pollenServo) {
        outtake.run(Outtake.shotPower(0));
        ElapsedTime spinUp = new ElapsedTime();
        while (opMode.opModeIsActive() && !outtake.isAtSpeed() && spinUp.seconds() < AUTO_SPINUP_MAX_SEC) {
            opMode.idle();
        }

        pollenServo.open();
        ElapsedTime timer = new ElapsedTime();
        while (opMode.opModeIsActive() && timer.seconds() < LATCH_OPEN_SEC + AUTO_FEED_SEC) {
            double feedTime = timer.seconds() - LATCH_OPEN_SEC;
            outtake.run(Outtake.shotPower(ballsFired(feedTime)));
            if (isFeedPulseOn(feedTime)) {
                intake.goForward();
            } else if (feedTime >= 0) {
                intake.runFirstOnly(); //keep the next ball queued up
            } else {
                intake.stop();
            }
            opMode.idle();
        }

        intake.stop();
        pollenServo.block();
        outtake.stop();
    }
}

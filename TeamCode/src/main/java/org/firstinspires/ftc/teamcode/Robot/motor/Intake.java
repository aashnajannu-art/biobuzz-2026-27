package org.firstinspires.ftc.teamcode.Robot.motor;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {
    private DcMotor intake;
    private DcMotor intake2;


    public void init(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake2 = hardwareMap.get(DcMotor.class, "intake2");

        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake2.setDirection(DcMotorSimple.Direction.FORWARD);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        stop();
    }

    //Power for both rollers while feeding balls into the outtake. Lower = balls go in more spread out.
    //Balls still bunch up -> lower it. Balls don't reach the wheel / feeding too slow -> raise it
    public static double FEED_POWER = 0.7;

    //Feed balls into the outtake (both rollers at FEED_POWER)
    public void feed() {
        intake.setPower(FEED_POWER);
        intake2.setPower(FEED_POWER);
    }

    //Power for both rollers while pulling the next ball back off the outtake wheel after a shot
    public static double BACKOFF_POWER = 0.4;

    //Run both rollers backward gently (pull the next ball away from the outtake wheel)
    public void backOff() {
        intake.setPower(-BACKOFF_POWER);
        intake2.setPower(-BACKOFF_POWER);
    }

    public void goForward() {
        intake.setPower(1.0);
        intake2.setPower(1.0);
    }

    public void goBackward() {
        intake.setPower(-1.0);
        intake2.setPower(-1.0);
    }

    //Only the first intake motor (pulls balls in, does not feed the outtake)
    public void runFirstOnly() {
        intake.setPower(1.0);
        intake2.setPower(0);
    }

    //Only the second set of rollers (feeds balls into the outtake)
    public void runSecondOnly() {
        intake.setPower(0);
        intake2.setPower(1.0);
    }

    public void stop() {
        intake.setPower(0);
        intake2.setPower(0);
    }
}

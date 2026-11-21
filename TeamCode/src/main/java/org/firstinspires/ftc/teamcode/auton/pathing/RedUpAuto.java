package org.firstinspires.ftc.teamcode.auton.pathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Robot.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.Robot.motor.Intake;
import org.firstinspires.ftc.teamcode.Robot.motor.Outtake;
import org.firstinspires.ftc.teamcode.Robot.servo.PollenServo;

//face angles: 0 = facing the wall like at the start, -90 = facing the garden, -180 = facing up the field
@Autonomous(name = "RedUpAuto")
public class RedUpAuto extends LinearOpMode {
    private MecanumDrivetrain drive = new MecanumDrivetrain();
    private Intake intake = new Intake();
    private Outtake outtake = new Outtake();
    private PollenServo pollenServo = new PollenServo();

    @Override
    public void runOpMode() throws InterruptedException {
        drive.init(hardwareMap);
        intake.init(hardwareMap);
        outtake.init(hardwareMap);
        pollenServo.init(hardwareMap);

        telemetry.addData("Place robot", "against the bottom wall at the Up start spot, intake facing the wall, outtake facing the hive");
        telemetry.update();

        waitForStart();

        shoot();

        //drive.driveInches(-2.5, 0.6, this);
        face(-90, 0.7);
        drive.strafeInches(-7, 0.6, this);

        intake.goForward();
        drive.driveInches(25, 0.4, this);
        face(-100, 0.6);
        drive.driveInches(30, 0.5, this);
        sleep(1500);
        intake.stop();

        drive.driveInches(-10, 0.6, this);
        face(180,0.7);
        drive.driveInches(110, 0.75, this);
        drive.strafeInches(30, 0.6, this);

        drive.driveInches(8, 0.6, this);

        shoot();

        drive.driveInches(-12,0.75,this);
        drive.strafeInches(-40,0.8,this);

       // face(-90, 0.6);
        // drive.driveInches(32, 0.6, this);
       // face(-180, 0.6);
        //drive.driveInches(90, 0.6, this);
       // face(-90, 0.6);
      //  drive.driveInches(6, 0.6, this);

       // drive.drive(0, 0, 0);
    }

    //turns to an angle from the starting direction: + = left, - = right
    private void face(double degrees, double power) {
        drive.pinpoint.update();
        drive.turnDegrees(AngleUnit.normalizeDegrees(degrees - drive.getHeadingDegrees()), power, this);
    }

    private void shoot() {
        outtake.run();
        ElapsedTime spinUp = new ElapsedTime();
        while (opModeIsActive() && !outtake.isAtSpeed() && spinUp.seconds() < 2) {
            idle();
        }

        pollenServo.open();
        intake.goForward();
        ElapsedTime feed = new ElapsedTime();
        while (opModeIsActive() && feed.seconds() < 2) {
            idle();
        }

        intake.stop();
        pollenServo.block();
        outtake.stop();
    }
}

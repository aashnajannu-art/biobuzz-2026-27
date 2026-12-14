package org.firstinspires.ftc.teamcode.auton.pathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.Robot.Shooter;
import org.firstinspires.ftc.teamcode.Robot.motor.Intake;
import org.firstinspires.ftc.teamcode.Robot.motor.Outtake;
import org.firstinspires.ftc.teamcode.Robot.servo.PollenServo;
@Disabled
@Autonomous(name = "RedAuton")
public class RedAuton extends LinearOpMode {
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

        waitForStart();

        drive.driveInches(-6, 0.4, this);
        shoot();
        drive.driveInches(-12, 0.4, this);
        drive.strafeInches(-40, 0.6, this);

    }

    private void shoot() {
        Shooter.shoot(this, outtake, intake, pollenServo);
    }
}

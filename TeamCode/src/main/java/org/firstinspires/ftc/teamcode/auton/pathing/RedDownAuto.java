package org.firstinspires.ftc.teamcode.auton.pathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Robot.AutoAim;
import org.firstinspires.ftc.teamcode.Robot.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.Robot.Shooter;
import org.firstinspires.ftc.teamcode.Robot.motor.Intake;
import org.firstinspires.ftc.teamcode.Robot.motor.Outtake;
import org.firstinspires.ftc.teamcode.Robot.servo.PollenServo;

//Same path as BlueDownAuto, but looks for the red tags
//face angles: 0 = facing the top wall like at the start, 90 = facing the left wall, 180 = facing down the field
@Autonomous(name = "RedDownAuto")
public class RedDownAuto extends LinearOpMode {
    private MecanumDrivetrain drive = new MecanumDrivetrain();
    private Intake intake = new Intake();
    private Outtake outtake = new Outtake();
    private PollenServo pollenServo = new PollenServo();
    private AutoAim autoAim = new AutoAim();

    //only shoot if one of these red tags is seen
    static final int[] SHOOT_TAGS = {30, 31, 32, 33};
    static final double TAG_TIMEOUT_SEC = 15;

    @Override
    public void runOpMode() throws InterruptedException {
        drive.init(hardwareMap);
        intake.init(hardwareMap);
        outtake.init(hardwareMap);
        pollenServo.init(hardwareMap);
        autoAim.init(hardwareMap, SHOOT_TAGS);

        telemetry.addData("Place robot", "against the top wall at the Down start spot, intake facing the wall, outtake facing the hive");
        telemetry.update();

        waitForStart();

        drive.driveInches(-5,0,this);
        //only shoot if tag 30-33 is seen; if not seen within TAG_TIMEOUT_SEC, skip straight to parking
        if (waitForTag()) {
            shoot();
        }

        //parking (same as BlueDownAuto)
        drive.driveInches(-9, 0.6, this);

        drive.strafeInches(-43,0.6,this);


        drive.drive(0, 0, 0);
        autoAim.stop();
    }

    //looks for tags 30-33 for up to TAG_TIMEOUT_SEC; true if one was seen
    private boolean waitForTag() {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < TAG_TIMEOUT_SEC) {
            autoAim.update(drive.updateHeading(), drive.getX(), drive.getY());
            if (autoAim.hasTarget()) {
                telemetry.addData("Tag", "saw ID " + autoAim.getTagId() + " -> shooting");
                telemetry.update();
                return true;
            }
            telemetry.addData("Looking for tag 30-33", "%.1f s", timer.seconds());
            telemetry.update();
            idle();
        }
        telemetry.addData("Tag", "not found -> parking");
        telemetry.update();
        return false;
    }

    //turns to an angle from the starting direction: + = left, - = right
    private void face(double degrees, double power) {
        drive.pinpoint.update();
        drive.turnDegrees(AngleUnit.normalizeDegrees(degrees - drive.getHeadingDegrees()), power, this);
    }

    //turns toward the center of the CELL (the 2 center tags of SHOOT_TAGS) while the wheel spins up, shoots,
    //then turns back to the angle it had before so the rest of the path is unchanged
    private void shoot() {
        Shooter.shoot(this, drive, autoAim, outtake, intake, pollenServo);
    }
}

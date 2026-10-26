package org.firstinspires.ftc.teamcode.teleop;

import static org.firstinspires.ftc.teamcode.auton.pathing.Tuning.drawCurrent;
import static org.firstinspires.ftc.teamcode.auton.pathing.Tuning.drawCurrentAndHistory;
import static org.firstinspires.ftc.teamcode.auton.pathing.Tuning.follower;
//import static org.firstinspires.ftc.teamcode.auton.pathing.Tuning.telemetryM;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot.Drivetrain;


@TeleOp(name="DrivetrainTest", group="TeleOp")
@Disabled
public class DrivetrainTest extends OpMode {

    Drivetrain drivetrain = new Drivetrain();

    @Override
    public void init() {
        drivetrain.init(hardwareMap);
        telemetry.addLine("Drivetrain Initialized");
    }

    @Override
    public void loop() {
        // Get inputs from controller
        double axial   = -gamepad1.left_stick_y;   // forward/back
        double lateral =  -gamepad1.left_stick_x;   // strafe
        double yaw     =  gamepad1.right_stick_x;  // turn

        // Send inputs to drivetrain
        drivetrain.drive(axial, lateral, yaw);

        // Debug telemetry
        telemetry.addData("Axial", axial);
        telemetry.addData("Lateral", lateral);
        telemetry.addData("Yaw", yaw);
        telemetry.update();
    }
}

//}


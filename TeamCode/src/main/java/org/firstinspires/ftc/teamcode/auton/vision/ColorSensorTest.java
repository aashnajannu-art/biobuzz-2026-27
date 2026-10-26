package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.util.Color;

@TeleOp
@Disabled
public class ColorSensorTest extends OpMode {
    TestBenchColor bench = new TestBenchColor();
    Color detectedColor;


    @Override
    public void init() {
        bench.init(hardwareMap);
    }


    @Override
    public void loop() {
        detectedColor = bench.getDetectedColor(telemetry);
        telemetry.addData("Color Detected", detectedColor);
    }
}

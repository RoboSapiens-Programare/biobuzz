package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DigitalChannel;

@Autonomous
@Configurable
public class SensorTest extends OpMode {
    private DigitalChannel dig1, dig2, dig3, dig4;

    @Override
    public void init() {
        dig1 = hardwareMap.get(DigitalChannel.class, "dig_1");
        dig2 = hardwareMap.get(DigitalChannel.class, "dig_2");
        dig3 = hardwareMap.get(DigitalChannel.class, "dig_3");
        dig4 = hardwareMap.get(DigitalChannel.class, "dig_4");

        dig1.setMode(DigitalChannel.Mode.INPUT);
        dig2.setMode(DigitalChannel.Mode.INPUT);
        dig3.setMode(DigitalChannel.Mode.INPUT);
        dig4.setMode(DigitalChannel.Mode.INPUT);
    }

    @Override
    public void loop() {
        telemetry.addData("dig 1", dig1.getState());
        telemetry.addData("dig 2", dig2.getState());
        telemetry.addData("dig 3", dig3.getState());
        telemetry.addData("dig 4", dig4.getState());
        telemetry.update();
    }
}

package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous
@Configurable
public class SweepTest extends OpMode {
    private static final double RANGE_DEGREES = 300.0;
    private static final double STEP_DEGREES = 60.0;
    private static final double STEP_SECONDS = 0.115;
    private static final double SWEEP_SECONDS = RANGE_DEGREES / STEP_DEGREES * STEP_SECONDS;

    private Servo left, right;

    public static double position = 0;
    public static double offset = 0;
    private final ElapsedTime timer = new ElapsedTime();

    @Override
    public void init() {
        left = hardwareMap.get(Servo.class, "turret_left");
        right = hardwareMap.get(Servo.class, "turret_right");

        left.setPosition(0.5);
        right.setPosition(0.5);
        timer.reset();
    }

    @Override
    public void init_loop() {
        left.setPosition(0.5+offset);
        right.setPosition(0.5+offset);
    }

    @Override
    public void loop() {
        if (timer.seconds() >= 1) {
            left.setPosition(position);
            right.setPosition(position);
            timer.reset();

            position = 1 - position;
        }

        telemetry.addData("position", position);
        telemetry.addData("degrees", position * RANGE_DEGREES);
        telemetry.update();
    }
}

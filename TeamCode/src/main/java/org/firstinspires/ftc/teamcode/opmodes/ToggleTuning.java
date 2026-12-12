package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.robotcore.internal.ui.UILocation;
import org.firstinspires.ftc.teamcode.robot.Robot;

/**
 * Flips {@link Robot#TUNING} and shows a toast on both the Robot Controller and the Driver Station,
 * then stops. Deliberately does not build a Robot: tuning is a static flag, so this works even with
 * hardware disconnected.
 */
@TeleOp(name = "Enable/Disable Tuning")
public class ToggleTuning extends OpMode {
    @Override
    public void init() {
        Robot.TUNING = !Robot.TUNING;
        AppUtil.getInstance().showToast(UILocation.BOTH, "Tuning " + (Robot.TUNING ? "ENABLED" : "DISABLED"));
        requestOpModeStop();
    }

    @Override
    public void loop() {}
}

package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.opmode.RobotOpMode;
import android.content.Context;
import android.widget.Toast;
@TeleOp
@Disabled
public class ToggleTuning extends RobotOpMode {
    @Override
    public void onUpdate() {
        requestOpModeStop();
    }

    @Override
    public void onInit() {
        Robot.TUNING = !Robot.TUNING;
        showToast(String.format("Tuning is %s", Robot.TUNING ? "on" : "off"));
    }

    private void showToast(final String message) {
        final Context context = hardwareMap.appContext;
        AppUtil.getInstance().runOnUiThread(new Runnable() {
            @Override
            public void run() {
                Toast.makeText(context, message, Toast.LENGTH_SHORT).show();
            }
        });
    }
}

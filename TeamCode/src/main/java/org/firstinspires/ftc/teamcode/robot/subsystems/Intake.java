package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import dev.frozenmilk.dairy.cachinghardware.CachingServo;
import org.firstinspires.ftc.teamcode.mechanisms.DebouncedSensor;
import org.firstinspires.ftc.teamcode.mechanisms.Roller;

@Configurable
public class Intake implements Subsystem {
    private enum Mode {
        PULL,
        PUSH,
        IDLE
    }

    private enum FlowerPosition {
        RAISED,
        LOWERED
    }

    private final Roller rollerOne = new Roller();
    private final Roller rollerTwo = new Roller();

    private final DebouncedSensor sensorOne;
    private final DebouncedSensor sensorTwo;
    private final DebouncedSensor sensorThree;
    private final DebouncedSensor sensorFour;

    private static final long SENSOR_DEBOUNCE_MS = 20;
    private static final long POLL_INTERVAL_MS = 100;

    private Mode mode = Mode.IDLE;

    private boolean force = false;
    private int ballCount = 0;

    private boolean staged;

    private final CachingServo flowerLeft, flowerRight;
    private FlowerPosition flowerPosition;

    /* CONFIGURABLES */
    public static double PULL_POWER_ONE = 0.62;
    public static double PULL_POWER_TWO = 0.34;
    public static double LOWERED_FLOWER_POSITION = 0.62;
    public static double RAISED_FLOWER_POSITION = 0.37;
    public static boolean USE_INTAKE_SENSORS = true;

    public Intake(HardwareMap hwMap) {
        rollerOne.addMotor(hwMap.get(DcMotorEx.class, "roller_one"), true);
        rollerTwo.addMotor(hwMap.get(DcMotorEx.class, "roller_two"));

        rollerOne.setPower(PULL_POWER_ONE);
        rollerTwo.setPower(PULL_POWER_TWO);

        if (USE_INTAKE_SENSORS) {
            sensorOne =
                    new DebouncedSensor(hwMap.get(DigitalChannel.class, "dig_3"), SENSOR_DEBOUNCE_MS, POLL_INTERVAL_MS);
            sensorTwo =
                    new DebouncedSensor(hwMap.get(DigitalChannel.class, "dig_4"), SENSOR_DEBOUNCE_MS, POLL_INTERVAL_MS);
            sensorThree =
                    new DebouncedSensor(hwMap.get(DigitalChannel.class, "dig_1"), SENSOR_DEBOUNCE_MS, POLL_INTERVAL_MS);
            sensorFour =
                    new DebouncedSensor(hwMap.get(DigitalChannel.class, "dig_2"), SENSOR_DEBOUNCE_MS, POLL_INTERVAL_MS);

            ballCount = sensorOne.get() + sensorTwo.get() + sensorThree.get() + sensorFour.get();
            staged = sensorOne.isOccupied() && sensorTwo.isOccupied();

        } else {
            sensorOne = null;
            sensorTwo = null;
            sensorThree = null;
            sensorFour = null;
        }

        flowerLeft = new CachingServo(hwMap.get(Servo.class, "left_flower_servo"));
        flowerRight = new CachingServo(hwMap.get(Servo.class, "right_flower_servo"));
        flowerRight.setDirection(Servo.Direction.REVERSE);
        flowerLeft.setDirection(Servo.Direction.REVERSE);
    }

    public void pullBalls() {
        pullBalls(false);
    }

    public void pullBalls(boolean force) {
        mode = Mode.PULL;
        this.force = force;
    }

    public void pushBalls() {
        mode = Mode.PUSH;
        force = false;
    }

    public void idle() {
        mode = Mode.IDLE;
        force = false;
    }

    public void lowerFlower() {
        flowerLeft.setPosition(LOWERED_FLOWER_POSITION);
        flowerRight.setPosition(LOWERED_FLOWER_POSITION);
        flowerPosition = FlowerPosition.LOWERED;
    }

    public void raiseFlower() {
        flowerRight.setPosition(RAISED_FLOWER_POSITION);
        flowerLeft.setPosition(RAISED_FLOWER_POSITION);
        flowerPosition = FlowerPosition.RAISED;
    }

    public void toggleFlower() {
        if (flowerPosition == FlowerPosition.RAISED) {
            lowerFlower();
        } else {
            raiseFlower();
        }
    }

    public int getBallCount() {
        return ballCount;
    }

    @Override
    public void init() {
        mode = Mode.IDLE;
    }

    @Override
    public void update() {
        updateSensors();
        applyMode();

        rollerOne.update();
        rollerTwo.update();
    }

    private void updateSensors() {
        if (!USE_INTAKE_SENSORS) {
            staged = false;
            return;
        }

        long now = System.currentTimeMillis();
        boolean changed =
                sensorOne.update(now) | sensorTwo.update(now) | sensorThree.update(now) | sensorFour.update(now);

        if (changed) {
            ballCount = sensorOne.get() + sensorTwo.get() + sensorThree.get() + sensorFour.get();
            staged = sensorOne.isOccupied() && sensorTwo.isOccupied();
        }
    }

    private void applyMode() {
        switch (mode) {
            case PULL:
                rollerOne.pull();
                if (staged && !force) {
                    rollerTwo.idle();
                } else {
                    rollerTwo.pull();
                }
                break;
            case PUSH:
                rollerOne.push();
                rollerTwo.push();
                break;
            case IDLE:
            default:
                rollerOne.idle();
                rollerTwo.idle();
                break;
        }
    }

    @Override
    public void reset() {
        mode = Mode.IDLE;
    }

    @Override
    public void stop() {
        idle();
        rollerOne.stop();
        rollerTwo.stop();
    }

    public double getMaxCurrent() {
        return Math.max(rollerOne.getMaxCurrent(), rollerTwo.getMaxCurrent());
    }

    public double getRollerOneCurrent() {
        return rollerOne.getMaxCurrent();
    }

    public double getRollerTwoCurrent() {
        return rollerTwo.getMaxCurrent();
    }
}

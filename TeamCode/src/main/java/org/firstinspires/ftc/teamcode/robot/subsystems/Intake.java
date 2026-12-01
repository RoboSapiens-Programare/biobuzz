package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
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

    private final DigitalChannel intakeSensorOne;
    private final DigitalChannel intakeSensorThree;
    private final DigitalChannel intakeSensorFour;

    private static final long SENSOR_DEBOUNCE_MS = 20;

    private Mode mode = Mode.IDLE;

    public static double PULL_POWER = 0.86;
    private boolean force = false;
    private int ballCount = 0;

    private boolean occupiedOne;
    private boolean occupiedFour;
    private boolean occupiedThree;
    private boolean staged;

    private long pendingSinceOneMs;
    private long pendingSinceTwoMs;
    private long pendingSinceThreeMs;

    private final Servo flowerLeft, flowerRight;
    private FlowerPosition flowerPosition;

    public Intake(HardwareMap hwMap) {
        rollerOne.addMotor(hwMap.get(DcMotorEx.class, "roller_one"), true);
        rollerTwo.addMotor(hwMap.get(DcMotorEx.class, "roller_two"));

        rollerOne.setPower(PULL_POWER);
        rollerTwo.setPower(0.41);

        intakeSensorOne = hwMap.get(DigitalChannel.class, "intake_sensor_one");
        intakeSensorThree = hwMap.get(DigitalChannel.class, "intake_sensor_four");
        intakeSensorFour = hwMap.get(DigitalChannel.class, "intake_sensor_three");


        intakeSensorOne.setMode(DigitalChannel.Mode.INPUT);
        intakeSensorThree.setMode(DigitalChannel.Mode.INPUT);
        intakeSensorFour.setMode(DigitalChannel.Mode.INPUT);

        occupiedOne = !intakeSensorOne.getState();
        occupiedFour = !intakeSensorFour.getState();
        occupiedThree = !intakeSensorThree.getState();
        ballCount = (occupiedOne ? 1 : 0) + (occupiedFour ? 1 : 0) + (occupiedThree ? 1 : 0);
        staged = occupiedOne && occupiedThree;

        flowerLeft = hwMap.get(Servo.class, "left_flower_servo");
        flowerRight = hwMap.get(Servo.class, "right_flower_servo");
        flowerRight.setDirection(Servo.Direction.REVERSE);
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
        flowerLeft.setPosition(0.4);
        flowerRight.setPosition(0.4);
        flowerPosition = FlowerPosition.LOWERED;
    }

    public void raiseFlower() {
        flowerRight.setPosition(0.78);
        flowerLeft.setPosition(0.78);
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

        raiseFlower();
    }

    @Override
    public void update() {
        long now = System.currentTimeMillis();
        boolean changed = false;

        boolean rawOne = !intakeSensorOne.getState();
        if (rawOne == occupiedOne) {
            pendingSinceOneMs = 0;
        } else if (pendingSinceOneMs == 0) {
            pendingSinceOneMs = now;
        } else if (now - pendingSinceOneMs >= SENSOR_DEBOUNCE_MS) {
            occupiedOne = rawOne;
            pendingSinceOneMs = 0;
            changed = true;
        }

        boolean rawTwo = !intakeSensorFour.getState();
        if (rawTwo == occupiedFour) {
            pendingSinceTwoMs = 0;
        } else if (pendingSinceTwoMs == 0) {
            pendingSinceTwoMs = now;
        } else if (now - pendingSinceTwoMs >= SENSOR_DEBOUNCE_MS) {
            occupiedFour = rawTwo;
            pendingSinceTwoMs = 0;
            changed = true;
        }

        boolean rawThree = !intakeSensorThree.getState();
        if (rawThree == occupiedThree) {
            pendingSinceThreeMs = 0;
        } else if (pendingSinceThreeMs == 0) {
            pendingSinceThreeMs = now;
        } else if (now - pendingSinceThreeMs >= SENSOR_DEBOUNCE_MS) {
            occupiedThree = rawThree;
            pendingSinceThreeMs = 0;
            changed = true;
        }

        if (changed) {
            ballCount = (occupiedOne ? 1 : 0) + (occupiedFour ? 1 : 0) + (occupiedThree ? 1 : 0);
            staged = occupiedOne && occupiedThree;
        }

        applyMode(staged);

        rollerOne.update();
        rollerTwo.update();
    }

    private void applyMode(boolean staged) {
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

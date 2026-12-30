package org.firstinspires.ftc.teamcode.mechanisms;



import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.HardwareMap;

import com.rmsftc.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.util.Direction;
import org.firstinspires.ftc.teamcode.planners.Constants;

public class Intake {
    CachedMotor mainMotor;

    Servo deployer;
    private boolean deployed = false;

    AllianceColor allianceColor;

    public enum Mode {
        FULL_POWER,
        LOW_POWER,
        IDLE,
        REVERSE,
        EJECTING,
        CUSTOM_POWER;
    }

    private Mode mode = Mode.IDLE;
    double customPower=0;
    private boolean modeSwitch = false;
    public boolean allowOverrideOverEject = false;

    public Intake(HardwareMap map, AllianceColor color) {
        this(new CachedMotor(map.get(DcMotorEx.class, Constants.Hardware.INTAKE_NAME), Constants.Intake.CACHE_INTERVAL_S),
                map.get(Servo.class, Constants.Hardware.DEPLOYER_NAME), color);
    }

    Intake(CachedMotor mainMotor, Servo deployer, AllianceColor color) {
        this.mainMotor = mainMotor;
        this.deployer = deployer;
        mainMotor.setDirection(Direction.REVERSE.toMotor());
        setDeployed(false);
        internalSet(0);
        this.allianceColor = color;
    }
    public Mode mode() {
        return mode;
    }

    /** Sets the deployable ramp: true = deployed (ramp down), false = stowed. */
    public void setDeployed(boolean deployed) {
        this.deployed = deployed;
        deployer.setPosition(deployerServoPosition());
    }

    private double deployerServoPosition() {
        double basePosition = deployed ? Constants.Intake.Deployer.DEPLOYED_POSITION : Constants.Intake.Deployer.STOWED_POSITION;
        return basePosition + Constants.Intake.Deployer.TRANSLATION_FACTOR;
    }

    public boolean isDeployed() {
        return deployed;
    }

    /** Last servo position the hardware reports, for telemetry:
     * commanded state (isDeployed) vs this distinguishes a command
     * that never ran from a write that never took. */
    public double deployerServoReportedPosition() {
        return deployer.getPosition();
    }
    public void setFullPower() {
        if (isEjecting() && !allowOverrideOverEject) return;
        mode = Mode.FULL_POWER;
        modeSwitch=true;
    }

    public void setLowPower() {
        if (isEjecting() && !allowOverrideOverEject) return;
        mode = Mode.LOW_POWER;
        modeSwitch = true;
    }

    public void stop() {
        if (isEjecting() && !allowOverrideOverEject) return;
        mode = Mode.IDLE;
        modeSwitch=true;
    }

    public void stopImmediately() {
        mode = Mode.IDLE;
        modeSwitch = true;
        internalSet(0);
        setDeployed(false);
    }

    public void reverse() {
        if (isEjecting() && !allowOverrideOverEject) return;
        mode = Mode.REVERSE;
        modeSwitch=true;
    }

    public void setCustomPower(double power) {
        if (isEjecting() && !allowOverrideOverEject) return;
        if (!(Math.abs(power) <= 1.0 && !Double.isNaN(power))) throw new IllegalArgumentException("Power must be between -1.0 and 1.0");
        mode = Mode.CUSTOM_POWER;
        customPower = power;
        modeSwitch=true;
    }

    public void setMode(Mode mode) {
        if (isEjecting() && !allowOverrideOverEject) return;
        this.mode = mode;
        modeSwitch = true;
    }


    public boolean isEjecting() {return mode==Mode.EJECTING;}
    public Mode prev = null;
    public void forceEject() {
        if (isEjecting() && !allowOverrideOverEject) return;
        prev = mode;
        mode = Mode.EJECTING;
        modeSwitch = true;
    }
    public void stopEjecting() {
        if (prev == null || prev == Mode.EJECTING) {
            mode = Mode.IDLE;
        } else {
            mode = prev;
        }
        modeSwitch = true;
    }

    /** End an eject by going to the given mode (e.g. the mode the intake
     * toggle button currently selects), instead of restoring the mode
     * saved when the eject started. */
    public void stopEjecting(Mode mode) {
        this.mode = mode;
        modeSwitch = true;
    }

    public void update() {//Twist twist) {
        // Re-assert the deployer servo every loop (2026-12-29:
        // deployer worked in teleop, not auto). Teleop toggles it
        // from the loop; auto commands it once from a runOnce in
        // the scheduler tick, and a single lost/overwritten write
        // then left the ramp stowed for the whole flower leg with
        // commanded telemetry still saying DEPLOYED. The commanded
        // state is the source of truth; writing the same position
        // each loop is idempotent for a positional servo.
        deployer.setPosition(deployerServoPosition());
        if (mode != Mode.EJECTING) prev = Mode.values()[mode.ordinal()];
        if (prev == Mode.EJECTING) prev = Mode.IDLE;
        //double twistDir = twist.vy;
        switch (mode) {
            case IDLE:
                if (modeSwitch) internalSet(0);
                break;
            case FULL_POWER:
                //internalSet(twistDir>=0?1:0.8);
                internalSet(Constants.Intake.FULL_POWER);
                break;
            case LOW_POWER:
                //internalSet(twistDir>=0?0.6:0.4);
                internalSet(Constants.Intake.LOW_POWER);
                break;
            case REVERSE:
                internalSet(Constants.Intake.REVERSE_POWER);
                break;
            case CUSTOM_POWER:
                internalSet(customPower);
                break;
            case EJECTING:
                internalSet(prev==Mode.LOW_POWER? -0.5: Constants.Intake.EJECT_POWER);
                break;
        }
        modeSwitch=false;
    }

    public boolean isModeSwitch() {
        return modeSwitch;
    }

    public void internalSet(double power) {
        mainMotor.setPower(power);
    }

    public String getDebugString() {
        return "Mode, " + mode.toString()
                + "\n Deployer: " + (deployed ? "DEPLOYED" : "STOWED");
    }
}

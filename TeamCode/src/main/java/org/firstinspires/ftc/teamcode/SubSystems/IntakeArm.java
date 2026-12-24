package org.firstinspires.ftc.teamcode.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.Util.Constants.intakeArmConstants;

public class IntakeArm {

    public final DcMotor intakeArm;
    public MotorPID intakeArmPID;

    private final TrapezoidProfile profile;
    private TrapezoidProfile.State profileGoal;
    private TrapezoidProfile.State profileSetpoint;
    private double armTargetRadians;

    private final ElapsedTime loopTimer = new ElapsedTime();

    public IntakeArm(HardwareMap hardwareMap) {
        intakeArm = hardwareMap.get(DcMotor.class, "intakeArm");
        intakeArm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeArm.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeArmPID = new MotorPID(
            intakeArm,
            intakeArmConstants.ARM_KP,
            intakeArmConstants.ARM_KI,
            intakeArmConstants.ARM_KD,
            intakeArmConstants.INTEGRAL_LIMIT,
            intakeArmConstants.ACCEPTABLE_ERROR
        );

        intakeArmPID.setFeedforward((positionTicks, error) -> {
            double radians = positionTicks / intakeArmConstants.RADIANS_TO_TICKS
                    + intakeArmConstants.HORIZONTAL_OFFSET_RADIANS;
            double gravityFF = intakeArmConstants.ARM_KG * Math.cos(radians);
            double staticFF = intakeArmConstants.ARM_KS * Math.signum(error);
            return gravityFF + staticFF;
        });

        profile = new TrapezoidProfile(new TrapezoidProfile.Constraints(
            intakeArmConstants.MAX_VELOCITY,
            intakeArmConstants.MAX_ACCELERATION
        ));

        double currentRadians = intakeArm.getCurrentPosition() / intakeArmConstants.RADIANS_TO_TICKS;
        profileGoal = new TrapezoidProfile.State(currentRadians, 0);
        profileSetpoint = new TrapezoidProfile.State(currentRadians, 0);
        armTargetRadians = currentRadians;
        loopTimer.reset();
    }

    public void armUp()   { setArmTargetPosition(intakeArmConstants.ARM_UP_RADIANS); }
    public void armDown() { setArmTargetPosition(intakeArmConstants.ARM_DOWN_RADIANS); }
    public void armIn()   { setArmTargetPosition(intakeArmConstants.ARM_IN_RADIANS); }

    public void setArmTargetPosition(double targetRadians) {
        armTargetRadians = targetRadians;
        profileGoal = new TrapezoidProfile.State(targetRadians, 0);
    }

    public boolean checkAcceptableError() {
        return intakeArmPID.isAtTarget();
    }
    
    public double getTargetPosition() {
        return intakeArmPID.getTarget() / intakeArmConstants.RADIANS_TO_TICKS;
    }

    public void setTargetToCurrentPos() {
        double currentRadians = intakeArm.getCurrentPosition() / intakeArmConstants.RADIANS_TO_TICKS;
        profileSetpoint = new TrapezoidProfile.State(currentRadians, 0.0);
        setArmTargetPosition(currentRadians);
    }

    public void zeroEncoder() {
        intakeArmPID.zeroEncoder();
        profileSetpoint = new TrapezoidProfile.State(0, 0);
        profileGoal = new TrapezoidProfile.State(0, 0);
        armTargetRadians = 0;
    }

    public void periodic() {
        double dt = Math.min(loopTimer.seconds(), intakeArmConstants.MAX_LOOP_DT);
        loopTimer.reset();

        profileSetpoint = profile.calculate(dt, profileSetpoint, profileGoal);

        double targetTicks = profileSetpoint.position * intakeArmConstants.RADIANS_TO_TICKS;
        intakeArmPID.setTarget(targetTicks);

        double velocityFF = intakeArmConstants.ARM_KV * profileSetpoint.velocity;
        intakeArmPID.periodic(velocityFF);
        
        if (getTargetPosition() < 0.1 && Math.abs(intakeArmPID.getError()) <= 150 && intakeArmPID.getPosition() < 70) {
            intakeArmPID.zeroEncoder();
            intakeArmPID.setTarget(0);
        }
    }
}

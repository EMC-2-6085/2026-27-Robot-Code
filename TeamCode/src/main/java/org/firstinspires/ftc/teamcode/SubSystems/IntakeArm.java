package org.firstinspires.ftc.teamcode.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.Util.Constants.intakeArmConstants;

public class IntakeArm {

    public final DcMotor intakeArm;
    public MotorPID intakeArmPID;

    private final TrapezoidProfile profile;
    private TrapezoidProfile.State profileGoal;
    private TrapezoidProfile.State profileSetpoint;
    private double armTargetRadians;

    public IntakeArm(HardwareMap hardwareMap) {
        intakeArm = hardwareMap.get(DcMotor.class, "intakeArm");
        intakeArm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        
        intakeArmPID = new MotorPID(
            intakeArm,
            intakeArmConstants.ARM_KP,
            intakeArmConstants.ARM_KI,
            intakeArmConstants.ARM_KD,
            intakeArmConstants.INTEGRAL_LIMIT,
            intakeArmConstants.ACCEPTABLE_ERROR
        );

        intakeArmPID.setFeedforward((positionTicks, error) -> {
            double radians = positionTicks / intakeArmConstants.RADIANS_TO_TICKS;
            double gravityFF = intakeArmConstants.ARM_KG * Math.cos(radians);
            double staticFF = 0.0;
            if (Math.abs(error) > intakeArmConstants.ACCEPTABLE_ERROR) {
                staticFF = intakeArmConstants.ARM_KS * Math.signum(error);
            }
            return gravityFF + staticFF;
        });

        //trapezoiding my little profile till i constraint
        TrapezoidProfile.Constraints constraints = new TrapezoidProfile.Constraints(
            intakeArmConstants.MAX_VELOCITY,
            intakeArmConstants.MAX_ACCELERATION
        );
        profile = new TrapezoidProfile(constraints);
        
        double currentRadians = intakeArm.getCurrentPosition() / intakeArmConstants.RADIANS_TO_TICKS;
        profileGoal = new TrapezoidProfile.State(currentRadians, 0);
        profileSetpoint = new TrapezoidProfile.State(currentRadians, 0);
        armTargetRadians = currentRadians;
    }

    public void armUp() {
        setArmTargetPosition(intakeArmConstants.ARM_UP_RADIANS);
    }

    public void armDown() {
        setArmTargetPosition(intakeArmConstants.ARM_DOWN_RADIANS);
    }

    public void armIn() {
        setArmTargetPosition(intakeArmConstants.ARM_IN_RADIANS);
    }

    public void setArmTargetPosition(double targetRadians) {
        armTargetRadians = targetRadians;
        profileGoal = new TrapezoidProfile.State(targetRadians, 0);
    }

    public boolean checkAcceptableError() {
        return intakeArmPID.isAtTarget();
    }

    public void setTargetToCurrentPos() {
        double currentRadians = intakeArm.getCurrentPosition() / intakeArmConstants.RADIANS_TO_TICKS;
        profileSetpoint = new TrapezoidProfile.State(currentRadians, 0.0);
        setArmTargetPosition(currentRadians);
    }

    public void periodic() {
        // Calculate smooth trapezoid profile setpoint (20ms loop time = 0.02s)
        profileSetpoint = profile.calculate(0.02, profileSetpoint, profileGoal);

        // Convert profile position setpoint from radians to encoder ticks and send to PID
        double targetTicks = profileSetpoint.position * intakeArmConstants.RADIANS_TO_TICKS;
        intakeArmPID.setTarget(targetTicks);

        // Run the PID loop handler
        intakeArmPID.periodic();
    }
}
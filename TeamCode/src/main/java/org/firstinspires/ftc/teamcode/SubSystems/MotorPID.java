package org.firstinspires.ftc.teamcode.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.function.BiFunction;

public class MotorPID {

    private final DcMotor motor;
    private double kP, kI, kD;
    private double integralLimit;
    private double acceptableError;

    private double targetTicks = 0;
    private double integralSum = 0;
    private double lastError = 0;
    
    private final ElapsedTime timer = new ElapsedTime();
    private BiFunction<Double, Double, Double> feedforwardFunction = null;

    private boolean powerMode = false;
    private double directPower = 0.0;

    public MotorPID(DcMotor motor, double kP, double kI, double kD, double integralLimit, double acceptableError) {
        this.motor = motor;
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.integralLimit = integralLimit;
        this.acceptableError = acceptableError;
        
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        timer.reset();
    }

    public void setGains(double kP, double kI, double kD) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
    }

    public void setFeedforward(BiFunction<Double, Double, Double> ff) {
        this.feedforwardFunction = ff;
    }

    public void setTarget(double targetTicks) {
        if (this.targetTicks != targetTicks) {
            this.integralSum = 0; // Reset windup on target change
        }
        this.targetTicks = targetTicks;
        this.powerMode = false;
    }

    public double getTarget() {
        return targetTicks;
    }

    public double getPosition() {
        return motor.getCurrentPosition();
    }

    public double getError() {
        return targetTicks - getPosition();
    }

    public boolean isAtTarget() {
        return Math.abs(getError()) <= acceptableError;
    }

    public void zeroEncoder() {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        targetTicks = 0;
        integralSum = 0;
    }

    public void setPower(double power) {
        this.powerMode = true;
        this.directPower = Math.max(-1.0, Math.min(1.0, power));
    }

    public void periodic() {
        if (powerMode) {
            motor.setPower(directPower);
            timer.reset();
            return;
        }

        double error = getError();
        double dt = timer.seconds();
        timer.reset();

        // Check deadband to prevent micro-oscillations
        if (Math.abs(error) <= acceptableError) {
            integralSum = 0;
            double ff = (feedforwardFunction != null) ? feedforwardFunction.apply(getPosition(), error) : 0.0;
            motor.setPower(ff);
            lastError = error;
            return;
        }

        // Proportional term
        double p = error * kP;

        // Integral term with anti-windup clamping
        integralSum += error * dt;
        if (integralLimit > 0) {
            integralSum = Math.max(-integralLimit, Math.min(integralLimit, integralSum));
        }
        double i = integralSum * kI;

        // Derivative term
        double derivative = (dt > 0) ? (error - lastError) / dt : 0;
        double d = derivative * kD;

        // Feedforward term (Gravity + Static Friction)
        double ff = 0.0;
        if (feedforwardFunction != null) {
            ff = feedforwardFunction.apply(getPosition(), error);
        }

        // Total output
        double output = p + i + d + ff;
        output = Math.max(-1.0, Math.min(1.0, output));

        motor.setPower(output);
        lastError = error;
    }
}
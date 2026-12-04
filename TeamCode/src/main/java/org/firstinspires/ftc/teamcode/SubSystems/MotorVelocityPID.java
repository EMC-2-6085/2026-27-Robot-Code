package org.firstinspires.ftc.teamcode.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

public class MotorVelocityPID {

    private final DcMotorEx motorEx;
    private final double encoderCPR;

    private double kP, kI, kD, kV;
    private double integralLimit;
    private double acceptableError;

    private double desiredTargetRPM = 0;
    private double currentRampTargetRPM = 0;
    private double maxAccelerationRPMPerSec = 0;

    private double integralSum = 0;
    private double lastError = 0;
    
    private long lastLoopTime = System.nanoTime();
    private boolean powerMode = false;
    private double directPower = 0;

    public MotorVelocityPID(DcMotor motor, double encoderCPR, double kP, double kI, double kD, double kV,
                                 double integralLimit, double acceptableError) {
        this.motorEx = (motor instanceof DcMotorEx) ? (DcMotorEx) motor : null;
        this.encoderCPR = encoderCPR;
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kV = kV;
        this.integralLimit = integralLimit;
        this.acceptableError = acceptableError;

        if (this.motorEx != null) {
            this.motorEx.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            this.motorEx.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        lastLoopTime = System.nanoTime();
    }

    public void setTargetRPM(double rpm) {
        this.powerMode = false;
        this.desiredTargetRPM = rpm;
        
        if (maxAccelerationRPMPerSec <= 0) {
            if (this.currentRampTargetRPM != rpm) {
                this.integralSum = 0;
            }
            this.currentRampTargetRPM = rpm;
        }
    }

    public void setMaxAcceleration(double maxAccelerationRPMPerSec) {
        this.maxAccelerationRPMPerSec = maxAccelerationRPMPerSec;
    }

    public void setPower(double power) {
        this.powerMode = true;
        this.directPower = Math.max(-1.0, Math.min(1.0, power));
        if (motorEx != null) motorEx.setPower(this.directPower);
    }

    public void reset() {
        this.integralSum = 0;
        this.lastError = 0;
        this.desiredTargetRPM = 0;
        this.currentRampTargetRPM = 0;
        this.lastLoopTime = System.nanoTime();
    }

    public double getRPM() {
        if (motorEx == null) return 0;
        return (motorEx.getVelocity() * 60.0) / encoderCPR;
    }

    public boolean isAtTarget() {
        return Math.abs(desiredTargetRPM - getRPM()) <= acceptableError;
    }

    public boolean isAtTargetRPM() {
        return isAtTarget();
    }

    public void periodic() {
        if (motorEx == null) return;

        if (powerMode) {
            motorEx.setPower(directPower);
            lastLoopTime = System.nanoTime();
            return;
        }

        long now = System.nanoTime();
        double dt = (now - lastLoopTime) / 1_000_000_000.0;
        lastLoopTime = now;
        
        if (dt <= 0 || dt > 0.5) dt = 0.02;

        if (maxAccelerationRPMPerSec > 0) {
            double maxDelta = maxAccelerationRPMPerSec * dt;
            if (currentRampTargetRPM < desiredTargetRPM) {
                currentRampTargetRPM = Math.min(desiredTargetRPM, currentRampTargetRPM + maxDelta);
            } else if (currentRampTargetRPM > desiredTargetRPM) {
                currentRampTargetRPM = Math.max(desiredTargetRPM, currentRampTargetRPM - maxDelta);
            }
        } else {
            currentRampTargetRPM = desiredTargetRPM;
        }

        if (currentRampTargetRPM == 0 && desiredTargetRPM == 0) {
            motorEx.setPower(0);
            integralSum = 0;
            lastError = 0;
            return;
        }

        double currentRPM = getRPM();
        double error = currentRampTargetRPM - currentRPM;

        double p = error * kP;

        integralSum += error * dt;
        if (integralLimit > 0) {
            integralSum = Math.max(-integralLimit, Math.min(integralLimit, integralSum));
        }
        double i = integralSum * kI;

        double derivative = (error - lastError) / dt;
        double d = derivative * kD;

        double ff = currentRampTargetRPM * kV;

        double output = ff + p + i + d;
        output = Math.max(-1.0, Math.min(1.0, output));

        motorEx.setPower(output);
        lastError = error;
    }

    public void stop() {
        powerMode = true;
        directPower = 0;
        desiredTargetRPM = 0;
        currentRampTargetRPM = 0;
        if (motorEx != null) motorEx.setPower(0);
    }

    public void setkP(double kP) { this.kP = kP; }
    public void setkI(double kI) { this.kI = kI; }
    public void setkD(double kD) { this.kD = kD; }
    public void setkV(double kV) { this.kV = kV; }

    public double getkP() { return this.kP; }
    public double getkI() { return this.kI; }
    public double getkD() { return this.kD; }
    public double getkV() { return this.kV; }
    public double getError() { return desiredTargetRPM - getRPM(); }
    public double getTargetRPM() { return desiredTargetRPM; }
    public double getRampedTargetRPM() { return currentRampTargetRPM; }
    public double getPower() { return motorEx != null ? motorEx.getPower() : 0; }
}
package org.firstinspires.ftc.teamcode.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.function.BiFunction;

public class MotorPID {

    private static final double MAX_DT = 0.1;

    private final DcMotor motor;
    private double kP, kI, kD;
    private double maxIntegralOutput;   // max POWER the I term can contribute
    private double acceptableError;

    private double targetTicks = 0;
    private double integralSum = 0;
    private double lastError = 0;

    private final ElapsedTime timer = new ElapsedTime();
    private BiFunction<Double, Double, Double> feedforwardFunction = null;

    private boolean powerMode = false;
    private double directPower = 0.0;

    // telemetry helpers
    private double lastP, lastI, lastD, lastFF, lastOutput;

    public MotorPID(DcMotor motor, double kP, double kI, double kD, double maxIntegralOutput, double acceptableError) {
        this.motor = motor;
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.maxIntegralOutput = maxIntegralOutput;
        this.acceptableError = acceptableError;

        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        lastError = getError();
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

    /** Does NOT reset the integral, so it is safe to call every loop with a moving setpoint. */
    public void setTarget(double targetTicks) {
        if (powerMode) {
            powerMode = false;
            reset(); // clean D and I when coming back from manual power
        }
        this.targetTicks = targetTicks;
    }

    public double getTarget() { return targetTicks; }
    public double getPosition() { return motor.getCurrentPosition(); }
    public double getError() { return targetTicks - getPosition(); }
    public boolean isAtTarget() { return Math.abs(getError()) <= acceptableError; }

    public double getP() { return lastP; }
    public double getI() { return lastI; }
    public double getD() { return lastD; }
    public double getFF() { return lastFF; }
    public double getOutput() { return lastOutput; }

    public void zeroEncoder() {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        targetTicks = 0;
        reset();
    }

    public void reset() {
        integralSum = 0;
        lastError = getError();
        timer.reset();
    }

    public void stop() {
        powerMode = true;
        directPower = 0.0;
        motor.setPower(0.0);
    }

    public void setPower(double power) {
        powerMode = true;
        directPower = Math.max(-1.0, Math.min(1.0, power));
    }

    public void periodic() {
        periodic(0.0);
    }

    /** extraFF is added to the output (e.g. kV * profile velocity). */
    public void periodic(double extraFF) {
        double dt = Math.min(timer.seconds(), MAX_DT);
        timer.reset();

        if (powerMode) {
            motor.setPower(directPower);
            lastOutput = directPower;
            return;
        }

        double position = getPosition(); // read once per loop
        double error = targetTicks - position;

        // P
        double p = kP * error;

        // I: clamp the sum so the I TERM never exceeds maxIntegralOutput
        double i = 0.0;
        if (kI > 0 && dt > 0) {
            integralSum += error * dt;
            double maxSum = maxIntegralOutput / kI;
            integralSum = Math.max(-maxSum, Math.min(maxSum, integralSum));
            i = kI * integralSum;
        }

        // D
        double d = 0.0;
        if (dt > 0) {
            d = kD * (error - lastError) / dt;
        }
        lastError = error;

        // Feedforward (gravity, static) plus extra (velocity)
        double ff = extraFF;
        if (feedforwardFunction != null) {
            ff += feedforwardFunction.apply(position, error);
        }

        double output = Math.max(-1.0, Math.min(1.0, p + i + d + ff));

        lastP = p;
        lastI = i;
        lastD = d;
        lastFF = ff;
        lastOutput = output;

        motor.setPower(output);
    }
}

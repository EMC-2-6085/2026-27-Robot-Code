package org.firstinspires.ftc.teamcode.SubSystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Lights {
    public final Servo light;
    public boolean isBlinking = false;

    private double setColor = 0.0;
    private boolean lightStateOn = false;
    private final ElapsedTime blinkTimer = new ElapsedTime();
    private double blinkIntervalSeconds = 0.5;

    public Lights(HardwareMap hardwareMap) {
        light = hardwareMap.get(Servo.class, "light");
    }

    //numbers stolen from gobilda
    public void setRed() { setColor(0.277); }

    public void setOrange() { setColor(0.333); }

    public void setYellow() { setColor(0.388); }

    public void setSage() { setColor(0.444); }

    public void setGreen() { setColor(0.500); }

    public void setAzure() { setColor(0.555); }

    public void setBlue() { setColor(0.611); }

    public void setIndigo() { setColor(0.666); }

    public void setViolet() { setColor(0.722); }

    public void setWhite() { setColor(1.000); }

    public void setOff() {
        setColor = 0.0;
        isBlinking = false;
        lightStateOn = false;
        light.setPosition(0.0);
    }

    public void setColor(double position) {
        setColor = position;
        lightStateOn = (position > 0.0);
        light.setPosition(position);
    }

    public double getColor() {
        return setColor;
    }

    public void startBlinking() {
        if (!isBlinking) {
            isBlinking = true;
            blinkTimer.reset();
        }
    }

    public void stopBlinking() {
        isBlinking = false;
        lightStateOn = (setColor > 0.0);
        light.setPosition(setColor);
    }

    public void toggleBlinking() {
        if (isBlinking) {
            stopBlinking();
        } else {
            startBlinking();
        }
    }

    public boolean getBlinking() {
        return isBlinking;
    }

    public void periodic() {
        if (!isBlinking || setColor == 0.0) {
            return;
        }

        if (blinkTimer.seconds() >= blinkIntervalSeconds) {
            lightStateOn = !lightStateOn;
            light.setPosition(lightStateOn ? setColor : 0.0);
            blinkTimer.reset();
        }
    }
}

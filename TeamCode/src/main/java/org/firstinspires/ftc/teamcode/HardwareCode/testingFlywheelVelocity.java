package org.firstinspires.ftc.teamcode.HardwareCode;

public class testingFlywheelVelocity {

    double testingFlywheelVelocity = 1200;
    double windowSize = 60;
    public testingFlywheelVelocity(double testingFlywheelVelocity, double WindowSize) {
        this.testingFlywheelVelocity = testingFlywheelVelocity;
        this.windowSize = WindowSize;
    }
    public void setTestingFlywheelVelocity(double newTestingFlywheelVelocity) { testingFlywheelVelocity = newTestingFlywheelVelocity; }
    public double getTestingFlywheelVelocity() { return testingFlywheelVelocity; }
    public void setWindowSize(double newWindowSize) { windowSize = newWindowSize; }
    public double getWindowSize() { return  windowSize; }
}

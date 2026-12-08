package org.firstinspires.ftc.teamcode.HardwareCode.PlayerSettings;

public class PlayerSettings {

    boolean fieldtoggle = false;
    double maxaccel = 4;
    double maxdecel = 4;
    double maxrotaccel = 4;
    double maxrotdecel = 4;
    public PlayerSettings(boolean fieldToggle, double maxAccel, double maxDecel, double maxRotAccel, double maxRotDecel) {
        this.fieldtoggle = fieldToggle;
        this.maxaccel = maxAccel;
        this.maxdecel = maxDecel;
        this.maxrotaccel = maxRotAccel;
        this.maxrotdecel = maxRotDecel;
    }
    public void setPlayerSettings(boolean newFieldToggle, double newMaxAccel, double newMaxDecel, double newMaxRotAccel, double newMaxRotDecel) {
        fieldtoggle = newFieldToggle;
        maxaccel = newMaxAccel;
        maxdecel = newMaxDecel;
        maxrotaccel = newMaxRotAccel;
        maxrotdecel = newMaxRotDecel;
    }
    public boolean getFieldToggle() { return fieldtoggle;}
    public double getMaxaccel() { return maxaccel;}
    public double getMaxdecel() { return maxdecel;}
    public double getMaxrotaccel() { return maxrotaccel;}
    public double getMaxrotdecel() { return maxrotdecel;}
}

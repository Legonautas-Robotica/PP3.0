package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Lanca {
    private DcMotorEx lan;
    private double gearRatio = 1;
    private double encoderCPM = 28;
    private double kS = 0.013, kV = 0.000181, kP = 0.04;

    public void init(HardwareMap h){
        lan = h.get(DcMotorEx.class, "lan");
        lan.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        lan.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    public void setMotorPower(double power){
        lan.setPower(power);
    }

    public double gerTicksPerSec(){
        return lan.getVelocity();
    }
    public double getRPM(){
        return ((gerTicksPerSec()) * 60) / (gearRatio*encoderCPM);
    }

}

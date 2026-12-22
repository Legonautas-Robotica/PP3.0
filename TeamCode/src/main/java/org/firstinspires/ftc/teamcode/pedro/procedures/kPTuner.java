package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Lanca;

@TeleOp
public class kPTuner extends OpMode {

    Lanca lan = new Lanca();
    public double kV = 0.000191;
    public double kS = 0.0143;
    public double kP = 0.0030;//0.0025
    public double veloAlvo = 2350;

    double[] aumento = {0.000001, 0.00001, 0.0001, 0.001, 0.01};
    int aumentoIndex = 2;

    @Override
    public void init(){
        lan.init(hardwareMap);

    }
    @Override
    public void loop(){

        if (gamepad1.dpadRightWasPressed() && aumentoIndex < 4) {
            aumentoIndex++;
        }

        else if (gamepad1.dpadLeftWasPressed() && aumentoIndex > 0) {
            aumentoIndex--;
        }

        if (gamepad1.a){
            veloAlvo = 2350;
        }
        else if (gamepad1.b){
            veloAlvo = 800;
        }

        double currentStep = aumento[aumentoIndex];

        if (gamepad1.dpadUpWasPressed()) { kP += currentStep; }
        if (gamepad1.dpadDownWasPressed()) { kP -= currentStep; }

        double feedForward = (kV * veloAlvo) + kS;
        double error =  veloAlvo - lan.getRPM();
        double feedBack = error * kP;

        lan.setMotorPower(feedForward + feedBack);

        telemetry.addData("Step", currentStep);
        telemetry.addData("kP", "%.6f", kP);
        telemetry.addData("Error", error);
        telemetry.addData("RPM", lan.getRPM());
        telemetry.addData("Ticks per sec", lan.gerTicksPerSec());

    }
}
package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Lanca;

@TeleOp
public class kVTuner extends OpMode {

    Lanca lan = new Lanca();
    public double  kV = 0.000191;
    public double kS = 0.0143;
    public double velocidadealvo = 2350;


    double[] aumento = {0.000001, 0.00001, 0.0001, 0.001, 0.01};
    int aumentoIndex = 4;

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
            velocidadealvo = 1500;
        } else if (gamepad1.b) {
            velocidadealvo = 800;
        }

        double currentStep = aumento[aumentoIndex];

        if (gamepad1.dpadUpWasPressed()) { kV += currentStep; }
        if (gamepad1.dpadDownWasPressed()) { kV -= currentStep; }

        double power = (kV * velocidadealvo)+ kS;
        lan.setMotorPower(power);

        telemetry.addData("Step", currentStep);
        telemetry.addData("kV", "%.6f", kV);
        telemetry.addData("RPM", lan.getRPM());
        telemetry.addData("Ticks per sec", lan.gerTicksPerSec());

    }
}
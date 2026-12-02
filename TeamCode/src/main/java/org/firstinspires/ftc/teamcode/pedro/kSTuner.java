package org.firstinspires.ftc.teamcode.pedro;


import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


@TeleOp
public class kSTuner extends OpMode {

    Lanca lan = new Lanca();
    public double  kS = 0.014;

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

        double currentStep = aumento[aumentoIndex];

        if (gamepad1.dpadUpWasPressed()) { kS += currentStep; }
        if (gamepad1.dpadDownWasPressed()) { kS -= currentStep; }

        lan.setMotorPower(kS);

        telemetry.addData("Step", currentStep);
        telemetry.addData("kS", "%.6f", kS);
        telemetry.addData("RPM", lan.getRPM());
        telemetry.addData("Ticks per sec", lan.gerTicksPerSec());

    }

}
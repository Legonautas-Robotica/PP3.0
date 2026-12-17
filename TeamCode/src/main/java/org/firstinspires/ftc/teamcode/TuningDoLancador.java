package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp
public class TuningDoLancador extends OpMode {
    public DcMotorEx lan;

    public double maiorvelo = 1500;
    public double menorvelo = 900;
    double velocidadeAlvo = maiorvelo;
    double P = 100.0;
    double F = 13.5020;
    double[] stepSizes = {10.0, 1.0, 0.1, 0.001, 0.0001};
    int stepIndex = 1;

    @Override
    public void init() {
        lan = hardwareMap.get(DcMotorEx.class, "lan");
        lan.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        lan.setDirection(DcMotorEx.Direction.FORWARD);

        PIDFCoefficients pid = new PIDFCoefficients(P, 0, 0, F);
        lan.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pid);
        telemetry.addLine("Init Complete");


    }

    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) {
            if (velocidadeAlvo == maiorvelo) {
                velocidadeAlvo = menorvelo;
            } else {
                velocidadeAlvo = maiorvelo;
            }
        }
        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            F -= stepSizes[stepIndex];
        }
        if (gamepad1.dpadRightWasPressed()) {
            F += stepSizes[stepIndex];
        }
        if (gamepad1.dpadUpWasPressed()) {
            P += stepSizes[stepIndex];
        }
        if (gamepad1.dpadDownWasPressed()) {
            P -= stepSizes[stepIndex];
        }

        PIDFCoefficients pid = new PIDFCoefficients(P, 0, 0, F);
        lan.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pid);

        lan.setVelocity(velocidadeAlvo);

        double velocidadeAtual = lan.getVelocity();
        double erro = velocidadeAlvo - velocidadeAtual;

        telemetry.addData("Target Velocity", velocidadeAlvo);
        telemetry.addData("Current Velocity", "%.2f", velocidadeAtual);
        telemetry.addData("Error", "%.2f", erro);
        telemetry.addLine("____________________");
        telemetry.addData("Tuning P", "%.4f (D-Pad U/D)", P);
        telemetry.addData("Tuning F", "%.4f (D-Pad L/R)", F);
        telemetry.addData("Step Size", "%.4f (B Button)", stepSizes[stepIndex]);
    }
}

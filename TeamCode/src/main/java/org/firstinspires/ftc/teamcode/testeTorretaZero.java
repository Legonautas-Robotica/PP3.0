package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp
public class testeTorretaZero extends OpMode {
    DcMotorEx motorTorreta;

    @Override
    public void init() {
        motorTorreta = hardwareMap.get(DcMotorEx.class, "torreta");
        motorTorreta.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorTorreta.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void loop() {
        telemetry.addData("Encoder Value", motorTorreta.getCurrentPosition());
        telemetry.update();
    }
}

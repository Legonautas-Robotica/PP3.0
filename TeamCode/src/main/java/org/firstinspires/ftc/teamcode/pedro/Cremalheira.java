package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.gamepad1;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class Cremalheira extends OpMode {
    Servo cremalheira1, cremalheira2;
    double[] aumento_ang = {0.005, 0.05};
    int ang_index = 1;
    double posicaoservolan1 = 0.5, posicaoservolan2 = 0.5;


    public void init() {

        cremalheira1 = hardwareMap.get(Servo.class, "cremalheira1");
        cremalheira2 = hardwareMap.get(Servo.class, "cremalheira2");
    }
    public void loop() {

        if (gamepad1.y){
            posicaoservolan1 = 0.6;
            posicaoservolan2 = 0.4;
        } else if (gamepad1.x) {
            posicaoservolan1 = 0.2;
            posicaoservolan2 = 0.6;

        }
        if (gamepad1.rightBumperWasPressed() && posicaoservolan1 < 0.7) {
            posicaoservolan1 += aumento_ang[ang_index];
            posicaoservolan2 -= aumento_ang[ang_index];
        }
        else if (gamepad1.leftBumperWasPressed() && posicaoservolan1 > 0) {
            posicaoservolan1 -= aumento_ang[ang_index];
            posicaoservolan2 += aumento_ang[ang_index];
        }
        cremalheira1.setPosition(posicaoservolan1);
        cremalheira2.setPosition(posicaoservolan2);

        telemetry.addData("Angulacao1", posicaoservolan1);
        telemetry.addData("Angulacao2", posicaoservolan2);
        telemetry.update();
    }
}
//0.6 0.2
//0.4 0.6

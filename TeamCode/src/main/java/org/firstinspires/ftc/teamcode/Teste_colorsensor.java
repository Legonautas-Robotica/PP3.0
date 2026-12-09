package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.Telemetry;
public class Teste_colorsensor {
    NormalizedColorSensor colorsensor;
    boolean detecteiazul = false;

    public Teste_colorsensor(HardwareMap hardwareMap) {
        colorsensor = hardwareMap.get(NormalizedColorSensor.class, "sensordecor");
        colorsensor.setGain(8);
    }


    public enum DetectedColor {
        red,
        blue,
        yellow,
        BLUE, UNKNOWN
    }

    public DetectedColor getDetectedColor(Telemetry telemetry){
        NormalizedRGBA colors = colorsensor.getNormalizedColors();


        float normRed, normGreen, normBlue;
        normRed = colors.red / colors.alpha;
        normGreen = colors.green / colors.alpha;
        normBlue = colors.blue / colors.alpha;



        telemetry.addData("red", normRed );
        telemetry.addData("green", normGreen);
        telemetry.addData("blue", normBlue);

        if (normBlue >= 0.1 && normBlue <= 0.13 && normGreen < 0.08){
            telemetry.addData("cor", "azul" );
            return  DetectedColor.blue;
        } else if (normBlue <= 0.05 && normGreen >= 0.09 ) {
            telemetry.addData("cor", "amarelo" );
            return  DetectedColor.yellow;
        }else {
            return DetectedColor.UNKNOWN;
        }
    }

}

// vermelho, verde, azul
// AZUL = <0.04, <0.08,>0.1
// AMARELO = >0.06,>0.1,<0.04
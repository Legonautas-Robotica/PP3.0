package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.broadcom.BroadcomColorSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Teste_colorsensor {
    private final BroadcomColorSensor colorsensor;

    public Teste_colorsensor(HardwareMap hardwareMap) {
        colorsensor = hardwareMap.get(BroadcomColorSensor.class, "sensordecor");

        BroadcomColorSensor.Parameters parameters = colorsensor.getParameters();
        parameters.lightSensorMeasRate = BroadcomColorSensor.LSMeasurementRate.R25ms;
        if (!colorsensor.initialize(parameters)) {
            throw new IllegalStateException("Nao foi possivel inicializar o sensor de cor.");
        }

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

        telemetry.addData("red", normRed);
        telemetry.addData("green", normGreen);
        telemetry.addData("blue", normBlue);

        if (normBlue >= 0.1 && normBlue <= 0.13 && normGreen < 0.08){
            telemetry.addData("cor", "azul" );
            return  DetectedColor.blue;
        } else if (normBlue <= 0.05 && normGreen >= 0.09 ) {
            telemetry.addData("cor", "amarelo" );
            return  DetectedColor.yellow;
        } else if (normRed >= 0.09 && normGreen < 0.1 && normBlue < 0.1 ) {
            telemetry.addData("cor", "vermelho" );
            return  DetectedColor.red;
        } else {
            return DetectedColor.UNKNOWN;
        }
    }

}

// vermelho, verde, azul
// AZUL = <0.04, <0.08,>0.1
// AMARELO = >0.06,>0.1,<0.04
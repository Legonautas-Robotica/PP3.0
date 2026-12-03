package org.firstinspires.ftc.teamcode.pedro.procedures;
import static java.lang.Math.abs;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.Objects;

public class Robo {
    DcMotorEx motorDID, motorDIE, motorTD, motorTE, lan;
    DcMotor intake, transferidor;
    private double gearRatio = 1;
    private double encoderCPM = 28;
    IMU imu;
    float multiplicadorVelocidade = 1.0f;
    int velocidadeAlvo = 2300;
    String statuslancador = "";
    Servo portinha, cremalheira1, cremalheira2;
    long timervelocidade = System.currentTimeMillis();
    double kS = 0.014;
    double kP = 0.003;
    double kV = 0.000190;
    double ff;
    double erro;
    double fB;
    double forca;
    String alianca;

    public Robo(HardwareMap h, String alianca) {
        intake = h.get(DcMotor.class, "Intake");
        transferidor = h.get(DcMotor.class, "transfer");
        lan = h.get(DcMotorEx.class, "lan");
        lan.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        lan.setDirection(DcMotorEx.Direction.REVERSE);

        cremalheira1 = h.get(Servo.class, "compressao");
        cremalheira1.setPosition(0.0);
        portinha = h.get(Servo.class, "porta");
        portinha.setPosition(0.15);

        transferidor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transferidor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        this.alianca = alianca;
    }

    public void coletar(boolean girarIntake, boolean girarTransfer) {
        if (girarIntake) {
            intake.setPower(1.0);
        } else {
            intake.setPower(0);
        }

        if (girarTransfer) {
            transferidor.setPower(1.0);
        } else {
            transferidor.setPower(0);
        }
    }

    public void comprePolen(){
        cremalheira1.setPosition(0.0);
    }

    public void compreNectar(){
        cremalheira1.setPosition(0.0);
    }


    public void abrir_servo() {
        portinha.setPosition(0.4);
    }

    public void fechar_servo() {
        portinha.setPosition(0.15);
    }

    public boolean pode_lancar() {
        if (Math.abs(getRPM() - velocidadeAlvo) <= 50) {
            return true;
        } else {
            return false;
        }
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
    public void ajustarvelocidade( double velocidadeAlvo){
        erro = (velocidadeAlvo - getRPM());
        ff = (kV * velocidadeAlvo) + kS;
        fB = erro * kP;
        forca = ff + fB;

        setMotorPower(forca);
    }

    public void mirar(double xR, double yR, double yG, double dist) {
        if (Objects.equals(alianca, "vermelho")) {
            if (yR > 95) { //to mirando no gol (57, 87)
                Math.asin((yR - yG) / dist);
                if (xR > 57) { //cateto oposto é o delta x

                } else { //cateto oposto é o delta y

                }
            }
        }
    }

    public void lancar() {
        long temporizadorLancamento = System.currentTimeMillis();
        while (System.currentTimeMillis() - temporizadorLancamento < 2000) {
            ajustarvelocidade(2300);
            if (pode_lancar()) {
                //abrir_servo();
                coletar(true, true);
            } else {
                //fechar_servo();
                coletar(false, false);
            }


            /*if (sensorSentinela) {
                temporizadorLancamento = System.currentTimeMillis();

            }
             */
        }
    }

}

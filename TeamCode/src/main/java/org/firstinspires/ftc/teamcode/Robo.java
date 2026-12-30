package org.firstinspires.ftc.teamcode;
import static java.lang.Math.abs;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

public class Robo {
    DcMotorEx motorDID, motorDIE, motorTD, motorTE, lan;
    DcMotor intake, transferidor;
    private double gearRatio = 1;
    private double encoderCPM = 28;
    double posicaoservolan1 = 0.5, posicaoservolan2 = 0.5, posicaoRampa = 0.5;
    IMU imu;
    float multiplicadorVelocidade = 1.0f;
    int velocidadeideal = 2300;
    String statuslancador = "";
    Servo portinha, cremalheira1, cremalheira2;
    ServoImplEx rampaFlower;
    long timervelocidade = System.currentTimeMillis();
    public double kV = 0.000191;
    public double kS = 0.0143;
    public double kP = 0.0030;
    double ff;
    double erro;
    double fB;
    double forca;
    String alianca;
    Torreta torreta;

    List<Double> gol1 = new ArrayList<>((java.util.Arrays.asList(57.0, 48.5)));
    List<Double> gol2 = new ArrayList<>((java.util.Arrays.asList(57.0, 96.0)));

    public Robo(HardwareMap h, String alianca) {
        intake = h.get(DcMotor.class, "Intake");
        transferidor = h.get(DcMotor.class, "transfer");
        lan = h.get(DcMotorEx.class, "lan");
        lan.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        lan.setDirection(DcMotorEx.Direction.FORWARD);

        portinha = h.get(Servo.class, "porta");
        portinha.setPosition(0.5);
        cremalheira1 = h.get(Servo.class, "cremalheira1");
        cremalheira2 = h.get(Servo.class, "cremalheira2");
        rampaFlower = h.get(ServoImplEx.class, "rampaFlower");
        rampaFlower.setPwmRange(new PwmControl.PwmRange(500, 2500));

        posicaoRampa = 0.5;
        rampaFlower.setPosition(posicaoRampa);


        posicaoservolan1 = 0.65;
        posicaoservolan2 = 0.3;

        ajustarcompressao("polen");

        transferidor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transferidor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferidor.setDirection(DcMotorSimple.Direction.REVERSE);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        this.alianca = alianca;

        if (Objects.equals(alianca, "vermelho")) {
            torreta = new Torreta(gol1.get(0), gol1.get(1), gol2.get(0), gol2.get(1));
            torreta.init(h);
        }
    }

    public void giraTudo(boolean girarIntake, boolean girarTransfer) {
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

        long coletatempo = System.currentTimeMillis();
        while ((System.currentTimeMillis() - coletatempo) < 3000) {

        }
    }

    public void baixar_rampaFlower() {
        posicaoRampa = 0.03;
        rampaFlower.setPosition(posicaoRampa);
    }

    public void subir_rampaFlower() {
        posicaoRampa = 0.5;
        rampaFlower.setPosition(posicaoRampa);
    }

    public void comprePolen(){
        cremalheira1.setPosition(0.0);
    }

    public void compreNectar(){
        cremalheira1.setPosition(0.0);
    }

    public void abrir_portinha() {
        portinha.setPosition(0.67);
    }

    public void ajustarcompressao(String elemento){
        if (Objects.equals(elemento, "polen")){
            posicaoservolan1 = 0.65;
            posicaoservolan2 = 0.3;

            velocidadeideal = 2300;
        }
        else if (Objects.equals(elemento, "nectar")) {
            posicaoservolan1 = 0.35;
            posicaoservolan2 = 0.75;

            velocidadeideal = 2475;
        }

        cremalheira1.setPosition(posicaoservolan1);
        cremalheira2.setPosition(posicaoservolan2);
        //ajustarvelocidade(velocidadeideal);
    }

    public void fechar_portinha() {
        portinha.setPosition(0.5);
    }

    public boolean pode_lancar() {
        if (Math.abs(getRPM() - velocidadeideal) <= 50) {
            return true;
        } else {
            return false;
        }
    }
    public void baixar_rampa(){
        posicaoRampa = 0.03;
    }
    public void subir_rampa(){
        posicaoRampa = 0.5;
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

    public void mirar(Follower follower) {
        torreta.update(follower);
    }

    public void lancar() {
        abrir_portinha();
        long temporizadorLancamento = System.currentTimeMillis();
        while (System.currentTimeMillis() - temporizadorLancamento < 3000) {
            ajustarvelocidade(velocidadeideal);
            if (pode_lancar()) {
                //abrir_servo();
                giraTudo(true, true);
            } else {
                //fechar_servo();
                giraTudo(false, false);
            }


            /*if (sensorSentinela) {
                temporizadorLancamento = System.currentTimeMillis();

            }
             */
        }
        fechar_portinha();
        giraTudo(false, false);
    }

}
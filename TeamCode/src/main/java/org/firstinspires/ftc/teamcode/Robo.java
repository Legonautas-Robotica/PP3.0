package org.firstinspires.ftc.teamcode;
import static java.lang.Math.abs;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

public class Robo {
    private static final double MAX_I_OUTPUT = 0.2;
    private static final double REFERENCE_VOLTAGE = 12.5;
    private static final double I_ZONE_RPM = 200.0;

    DcMotorEx motorDID, motorDIE, motorTD, motorTE, lan;
    DcMotor intake, transferidor;
    private double gearRatio = 1;
    private double encoderCPM = 28;
    double posicaoservolan1 = 0.5, posicaoservolan2 = 0.5, posicaoRampa = 0.5;
    IMU imu;
    float multiplicadorVelocidade = 1.0f;
    int velocidadeideal = 2250;
    String statuslancador = "";
    Servo portinha, cremalheira1, cremalheira2;
    ServoImplEx rampaFlower;
    private VoltageSensor bateria;
    long timervelocidade = System.currentTimeMillis();
    public double kP = 0.00300;
    public double kI = 0.00200;
    public double kD = 0.000005;
    public double kF = 0.000700;
    public double kV = 0.000203;
    double ff;
    double erro;
    double fB;
    double forca;
    private double integralLancador;
    private double rpmAnterior;
    private long ultimaAtualizacaoLancadorNanos;
    String alianca;
    TorretaSimples torreta;

    List<Double> gol1 = new ArrayList<>((java.util.Arrays.asList(58.0, 56.5)));
    List<Double> gol2 = new ArrayList<>((java.util.Arrays.asList(58.0, 88.0)));

    public Robo(HardwareMap h, String alianca) {
        intake = h.get(DcMotor.class, "Intake");
        transferidor = h.get(DcMotor.class, "transfer");
        lan = h.get(DcMotorEx.class, "lan");
        lan.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        lan.setDirection(DcMotorEx.Direction.FORWARD);
        bateria = h.voltageSensor.iterator().next();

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
            torreta = new TorretaSimples(gol1.get(0), gol1.get(1), gol2.get(0), gol2.get(1));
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
        double rpm = getRPM();
        long agora = System.nanoTime();
        double dt = ultimaAtualizacaoLancadorNanos == 0L
                ? 0.02
                : Math.max((agora - ultimaAtualizacaoLancadorNanos) / 1_000_000_000.0, 0.001);
        ultimaAtualizacaoLancadorNanos = agora;

        if (velocidadeAlvo <= 0.0) {
            erro = -rpm;
            ff = 0.0;
            fB = 0.0;
            forca = 0.0;
            integralLancador = 0.0;
            rpmAnterior = rpm;
            setMotorPower(0.0);
            return;
        }

        erro = velocidadeAlvo - rpm;
        double derivada = -(rpm - rpmAnterior) / dt;
        rpmAnterior = rpm;

        if (kI > 0.0 && Math.abs(erro) < I_ZONE_RPM) {
            double integralMaxima = MAX_I_OUTPUT / kI;
            integralLancador = Range.clip(
                    integralLancador + erro * dt,
                    -integralMaxima,
                    integralMaxima
            );
        } else {
            integralLancador = 0.0;
        }

        double tensao = bateria.getVoltage();
        if (!Double.isFinite(tensao) || tensao <= 0.0) {
            throw new IllegalStateException(
                    "A tensao da bateria deve ser positiva para controlar o lancador."
            );
        }
        ff = (kV * velocidadeAlvo + kF) * (REFERENCE_VOLTAGE / tensao);
        fB = kP * erro + kI * integralLancador + kD * derivada;
        forca = Range.clip(ff + fB, 0.0, 1.0);
        setMotorPower(forca);
    }

    public void mirar(Follower follower) {
        torreta.update(follower);
    }

    public CommandBuilder lancarCommand() {
        long[] inicioNanos = {0L};
        return Command.build()
                .setStart(() -> {
                    abrir_portinha();
                    inicioNanos[0] = System.nanoTime();
                })
                .setExecute(() -> {
                    ajustarvelocidade(velocidadeideal);
                    boolean pronto = pode_lancar();
                    giraTudo(pronto, pronto);
                })
                .setDone(() -> System.nanoTime() - inicioNanos[0] >= 3_000_000_000L)
                .setEnd(endCondition -> {
                    fechar_portinha();
                    giraTudo(false, false);
                });
    }

    public CommandBuilder coletarCommand(boolean girarIntake, boolean girarTransfer) {
        long[] inicioNanos = {0L};
        return Command.build()
                .setStart(() -> {
                    giraTudo(girarIntake, girarTransfer);
                    inicioNanos[0] = System.nanoTime();
                })
                .setDone(() -> System.nanoTime() - inicioNanos[0] >= 3_000_000_000L)
                .setEnd(endCondition -> giraTudo(false, false));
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
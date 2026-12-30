package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "PIDFTorreta")
public class PIDFTorreta extends OpMode {
    private static final double TICKS_POR_GRAU = 28.0 * 15.0 / 360.0;
    private static final double TOLERANCIA = 0.5;   // graus
    private static final double I_ZONA = 8.0;       // graus
    private static final double MAX_POWER = 0.5;
    private static final double MIN_ANGULO = -170;
    private static final double MAX_ANGULO = 170;

    private double kP = 0.015, kI = 0.02, kD = 0.00075, kF = 0.05, kV = 0.0;
    private boolean varrendo = false;
    private double tempoVarredura = 0;

    private DcMotorEx motor;
    private final ElapsedTime timer = new ElapsedTime();
    private final String[] nomes = {"P", "I", "D", "F", "V"};
    private final double[] passos = {0.01, 0.001, 0.0001, 0.00001};
    private int ganho = 0, passo = 1;
    private double alvo = 0, integral = 0, erroAnterior = 0;

    @Override
    public void init() {
        motor = hardwareMap.get(DcMotorEx.class, "torreta");
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void start() {
        timer.reset();
    }

    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) ganho = (ganho + 1) % nomes.length;
        if (gamepad1.bWasPressed()) passo = (passo + 1) % passos.length;
        if (gamepad1.dpadUpWasPressed()) ajustar(passos[passo]);
        if (gamepad1.dpadDownWasPressed()) ajustar(-passos[passo]);

        // Sinal invertido: power positivo diminui o angulo
        double atual = -motor.getCurrentPosition() / TICKS_POR_GRAU;
        double dt = Math.max(timer.seconds(), 0.001);
        timer.reset();

        // Angulo manual: passos, posicoes fixas e analogico (esquerda = anti-horario)
        if (gamepad1.dpadLeftWasPressed()) { alvo += 15; varrendo = false; }
        if (gamepad1.dpadRightWasPressed()) { alvo -= 15; varrendo = false; }
        if (gamepad1.leftBumperWasPressed()) { alvo = 60; varrendo = false; }
        if (gamepad1.rightBumperWasPressed()) { alvo = -60; varrendo = false; }
        if (gamepad1.aWasPressed()) { alvo = 0; varrendo = false; }
        if (Math.abs(gamepad1.left_stick_x) > 0.1) {
            alvo -= gamepad1.left_stick_x * 90 * Math.min(dt, 0.05);
        }
        double velAlvo = -gamepad1.left_stick_x * 90;
        if (Math.abs(gamepad1.left_stick_x) <= 0.1) velAlvo = 0;

        // X: liga/desliga o alvo em movimento (para ajustar o kV)
        if (gamepad1.xWasPressed()) {
            varrendo = !varrendo;
            tempoVarredura = 0;
        }

        if (varrendo) {
            tempoVarredura += Math.min(dt, 0.05);
            alvo = 60 * Math.sin(1.5 * tempoVarredura);
            velAlvo = 90 * Math.cos(1.5 * tempoVarredura);
        }
        alvo = Range.clip(alvo, MIN_ANGULO, MAX_ANGULO);

        double erro = alvo - atual;

        double derivada = (erro - erroAnterior) / dt;
        erroAnterior = erro;

        if (Math.abs(erro) < I_ZONA) integral += erro * dt;
        else integral = 0;

        double f = Math.abs(erro) > TOLERANCIA ? kF * Math.signum(erro) : 0;

        double saida = kP * erro + kI * integral + kD * derivada + f + kV * velAlvo;
        saida = Range.clip(saida, -MAX_POWER, MAX_POWER);
        motor.setPower(-saida);

        telemetry.addData("Editando", "%s (passo %.5f)", nomes[ganho], passos[passo]);
        telemetry.addData("PIDF", "P=%.5f I=%.5f D=%.5f F=%.5f V=%.5f",
                kP, kI, kD, kF, kV);
        telemetry.addData("Alvo", "%.1f", alvo);
        telemetry.addData("Atual", "%.1f", atual);
        telemetry.addData("Erro", "%.1f", erro);
    }

    private void ajustar(double d) {
        switch (ganho) {
            case 0: kP = Math.max(0, kP + d); break;
            case 1: kI = Math.max(0, kI + d); break;
            case 2: kD = Math.max(0, kD + d); break;
            case 3: kF = Math.max(0, kF + d); break;
            case 4: kV = Math.max(0, kV + d); break;
        }
    }
}
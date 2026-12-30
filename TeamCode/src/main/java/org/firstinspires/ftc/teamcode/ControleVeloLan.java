package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "PIDFLancador")
public class ControleVeloLan extends OpMode {
    private static final double TICKS_POR_REV = 28.0;
    private static final double TOLERANCIA = 50;    // RPM
    private static final double I_ZONA = 200;       // RPM
    private static final double MAX_I = 0.2;        // limite da potência do termo I
    private static final double TENSAO_REF = 12.5;

    // F = kS (vence o atrito), V = kV (potência por RPM)
    private double kP = 0.00, kI = 0.0, kD = 0.0, kF = 0.000700, kV = 0.000203;

    private DcMotorEx motor;
    private DcMotor intake, transfer;
    private Servo porta, cremalheira1, cremalheira2;
    private VoltageSensor bateria;

    private final ElapsedTime timer = new ElapsedTime();
    private final String[] nomes = {"P", "I", "D", "F", "V"};
    private final double[] passos = {0.001, 0.0001, 0.00001, 0.000001};
    private int ganho = 0, passo = 1;
    private boolean ligado = false;
    private double alvo = 2300, integral = 0, rpmAnterior = 0;

    @Override
    public void init() {
        motor = hardwareMap.get(DcMotorEx.class, "lan");
        motor.setDirection(DcMotorEx.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake = hardwareMap.get(DcMotor.class, "Intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        porta = hardwareMap.get(Servo.class, "porta");
        cremalheira1 = hardwareMap.get(Servo.class, "cremalheira1");
        cremalheira2 = hardwareMap.get(Servo.class, "cremalheira2");
        bateria = hardwareMap.voltageSensor.iterator().next();

        polen();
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

        // A: liga/desliga. Setas laterais: alvo. LB: pólen. RB: néctar
        if (gamepad1.aWasPressed()) ligado = !ligado;
        if (gamepad1.dpadRightWasPressed()) alvo += 25;
        if (gamepad1.dpadLeftWasPressed()) alvo -= 25;
        if (gamepad1.leftBumperWasPressed()) polen();
        if (gamepad1.rightBumperWasPressed()) nectar();
        alvo = Range.clip(alvo, 0, 5000);

        double rpm = motor.getVelocity() * 60.0 / TICKS_POR_REV;
        double dt = Math.max(timer.seconds(), 0.001);
        timer.reset();

        double erro = alvo - rpm;
        // derivada da medida: não dá salto quando o alvo muda
        double derivada = -(rpm - rpmAnterior) / dt;
        rpmAnterior = rpm;

        double saida = 0;
        if (ligado && alvo > 0) {
            if (kI > 0 && Math.abs(erro) < I_ZONA) {
                integral = Range.clip(integral + erro * dt, -MAX_I / kI, MAX_I / kI);
            } else {
                integral = 0;
            }

            double ff = (kV * alvo + kF) * (TENSAO_REF / bateria.getVoltage());
            saida = Range.clip(ff + kP * erro + kI * integral + kD * derivada, 0, 1);
        } else {
            integral = 0;
        }
        motor.setPower(saida);

        boolean pronto = ligado && Math.abs(erro) <= TOLERANCIA;
        boolean disparar = ligado && gamepad1.right_trigger > 0.5;
        porta.setPosition(disparar ? 0.67 : 0.5);
        double alimentacao = disparar && pronto ? 1.0 : 0;
        intake.setPower(alimentacao);
        transfer.setPower(alimentacao);

        telemetry.addData("Lancador", ligado ? "LIGADO" : "desligado");
        telemetry.addData("Editando", "%s (passo %.6f)", nomes[ganho], passos[passo]);
        telemetry.addData("PIDF", "P=%.6f I=%.6f D=%.6f F=%.6f V=%.6f",
                kP, kI, kD, kF, kV);
        telemetry.addData("Alvo", "%.0f", alvo);
        telemetry.addData("Atual", "%.0f", rpm);
        telemetry.addData("Erro", "%.0f", erro);
        telemetry.addData("Potencia", "%.2f", saida);
        telemetry.addData("Bateria", "%.1f", bateria.getVoltage());
    }
    private void polen() {
        cremalheira1.setPosition(0.65);
        cremalheira2.setPosition(0.3);
        alvo = 2300;
    }

    private void nectar() {
        cremalheira1.setPosition(0.35);
        cremalheira2.setPosition(0.75);
        alvo = 2475;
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
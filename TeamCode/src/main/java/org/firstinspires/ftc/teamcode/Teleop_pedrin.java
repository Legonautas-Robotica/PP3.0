package org.firstinspires.ftc.teamcode;
import static java.lang.Math.abs;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import java.util.ArrayList;
import java.util.List;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;

import org.firstinspires.ftc.teamcode.pedro.Constants;


@TeleOp
public class Teleop_pedrin extends OpMode {

    Servo cremalheira1, cremalheira2;
    ServoImplEx rampaFlower;
    double[] aumento_ang = {0.005, 0.05};
    int ang_index = 0;
    double posicaoservolan1 = 0.5, posicaoservolan2 = 0.5, posicaoRampa = 0.5;
    DcMotorEx lan;
    DcMotor intake, transferidor;

    float multiplicadorVelocidade = 1.0f;
    int velocidadeideal = 2300, tempoEmMilissegundosParaAjustarOLancador = 500;
    String statuslancador = "";
    private Follower follower;
    String mirar = "";

    public Robo mecanismos;

    double xRobo, yRobo, dist, distParaAlvo, headingRobo = 0;

    long timervelocidade = System.currentTimeMillis(), timersensor = System.currentTimeMillis(), diferencaTempo;

    List<Double> gol1 = new ArrayList<>((java.util.Arrays.asList(57.0, 48.5)));
    List<Double> gol2 = new ArrayList<>((java.util.Arrays.asList(57.0, 96.0)));

    double xA, yA, distanciaIdeal = 35.0, ygol2 = gol2.get(1), xgol2 = gol2.get(0), yGol1 = gol1.get(1), xGol1 = gol1.get(0);

    private final PoseFactory p = PoseFactory.degrees(); // add this
    private final Pose startPose = p.of(62.5, 133.0, 270);
    private Pose poseLan;
    boolean seguindoTrajetoria = false;

    public Path cT(Pose posicaoInicial, Pose posicaoFinal) {
        return Paths.line(posicaoInicial, posicaoFinal).linear(posicaoFinal, posicaoInicial);
    }

    Teste_colorsensor sensor;
    Teste_colorsensor.DetectedColor ultimacorLida = Teste_colorsensor.DetectedColor.yellow;

    private Limelight3A limelight3A;
    Torreta torreta;

    @Override
    public void init() {

        //limelight3A = hardwareMap.get(Limelight3A.class,"limelight");
        //limelight3A.pipelineSwitch(8);


        cremalheira1 = hardwareMap.get(Servo.class, "cremalheira1");
        cremalheira2 = hardwareMap.get(Servo.class, "cremalheira2");
        rampaFlower = hardwareMap.get(ServoImplEx.class, "rampaFlower");
        rampaFlower.setPwmRange(new PwmControl.PwmRange(500, 2500));

        posicaoRampa = 0.5;
        rampaFlower.setPosition(posicaoRampa);

        posicaoservolan1 = 0.65;
        posicaoservolan2 = 0.3;

        transferidor = hardwareMap.get(DcMotor.class, "transfer");
        transferidor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transferidor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake = hardwareMap.get(DcMotor.class, "Intake");

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        follower = Constants.create(hardwareMap);

        mecanismos = new Robo(hardwareMap, "vermelho");

        sensor = new Teste_colorsensor(hardwareMap);

        torreta = new Torreta(gol1.get(0), gol1.get(1), gol2.get(0), gol2.get(1));
        torreta.init(hardwareMap);
    }

    @Override
    public void start() {
        follower.setPose(startPose);
        //limelight3A.start();
    }


    @Override
    public void loop() {
        //LLResult llResult = limelight3A.getLatestResult();


        if (gamepad1.y) {
            posicaoservolan1 = 0.65;
            posicaoservolan2 = 0.3;

            velocidadeideal = 2300;

        } else if (gamepad1.x) {
            posicaoservolan1 = 0.35;
            posicaoservolan2 = 0.75;

            velocidadeideal = 2475;

        }
        if (gamepad1.dpadRightWasPressed()) {
            posicaoRampa = Math.min(1.0, posicaoRampa + aumento_ang[ang_index]);
        } else if (gamepad1.dpadLeftWasPressed()) {
            posicaoRampa = Math.max(0.0, posicaoRampa - aumento_ang[ang_index]);
        }

        if (gamepad2.x) {
            posicaoRampa = 0.03;
        } else if (gamepad2.y) {
            posicaoRampa = 0.5;
        }

        rampaFlower.setPosition(posicaoRampa);

        cremalheira1.setPosition(posicaoservolan1);
        cremalheira2.setPosition(posicaoservolan2);
        mecanismos.ajustarvelocidade(velocidadeideal);

        if (!seguindoTrajetoria) {
            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    (gamepad1.left_trigger - gamepad1.right_trigger),
                    follower.pose().heading()
            );
            follower.manual(powers);
        }

        follower.update();

        torreta.update(follower);

        xRobo = follower.pose().x();
        yRobo = follower.pose().y();


        // telemetry.addData("X", "%.2f", xRobo);
        // telemetry.addData("Y", "%.2f", yRobo);
        //telemetry.addData("Heading atual", "%.2f", Math.toDegrees(follower.pose().heading()));
        //telemetry.addData("Heading alvo", "%.2f", headingRobo);
        // telemetry.addData("Seguindo trajetória", seguindoTrajetoria);
        // um único update no final


        // lan.setPower(gamepad1.right _stick_y*0.7);

        diferencaTempo = System.currentTimeMillis() - timersensor;
        if (gamepad2.right_trigger_pressed) {
            transferidor.setPower(-0.9);
        } else if (gamepad2.left_trigger_pressed && diferencaTempo > tempoEmMilissegundosParaAjustarOLancador) { //(diferencaTempo < 100 || diferencaTempo > 1000)      diferencaTempo > tempoEmMilissegundosParaAjustarOLancador
            transferidor.setPower(1.0);
        } else {
            transferidor.setPower(0);
        }

        if (gamepad2.right_bumper) {
            intake.setPower(-1.0);
        } else if (gamepad2.left_bumper) {
            intake.setPower(1.0);
        } else {
            intake.setPower(0);
        }



        if (gamepad1.a) {
             mecanismos.abrir_servo();
        } else if (gamepad1.b || (abs(gamepad1.left_stick_y) > 0.2 || abs(gamepad1.left_stick_x) > 0.2)) {
             mecanismos.fechar_servo();
        }



        if (gamepad1.dpad_up && System.currentTimeMillis() - timervelocidade > 500) {
            velocidadeideal += 25;
            timervelocidade = System.currentTimeMillis();
        } else if (gamepad1.dpad_down && System.currentTimeMillis() - timervelocidade > 500) {
            velocidadeideal -= 25;
            timervelocidade = System.currentTimeMillis();
        }

        if (abs(mecanismos.getRPM() - velocidadeideal) < 25) {
            statuslancador = "pode lançar";
        } else {
            statuslancador = "não lança";
        }

        if (gamepad1.leftBumperWasPressed()) {
            if (yRobo < 45 || yRobo > 95) {

                seguindoTrajetoria = true;
                headingRobo = Math.toDegrees(follower.pose().heading());

                if (yRobo < 45) {
                    dist = Math.sqrt(Math.pow(gol1.get(0) - xRobo, 2) +
                            (Math.pow(gol1.get(1) - yRobo, 2)));
                    xA = xRobo - ((dist - distanciaIdeal) * (xRobo - xGol1)) / dist;
                    yA = yRobo - ((dist - distanciaIdeal) * (yRobo - yGol1)) / dist;
                } else {
                    dist = Math.sqrt(Math.pow(gol2.get(0) - xRobo, 2) +
                            (Math.pow(gol2.get(1) - yRobo, 2)));
                    xA = xRobo - ((dist - distanciaIdeal) * (xRobo - xgol2)) / dist;
                    yA = yRobo - ((dist - distanciaIdeal) * (yRobo - ygol2)) / dist;
                }

                poseLan = p.of(xA, yA, headingRobo);
                follower.follow(cT(follower.pose(), poseLan));

            }
        }

        if (seguindoTrajetoria) {
            distParaAlvo = Math.sqrt(Math.pow(xA - xRobo, 2) + Math.pow(yA - yRobo, 2));

            if (abs(gamepad1.left_stick_y) > 0.2 || abs(gamepad1.left_stick_x) > 0.2 || distParaAlvo < 1) {
                seguindoTrajetoria = false;
            }
        }


        if (diferencaTempo > 100) {
            Teste_colorsensor.DetectedColor corLida = sensor.getDetectedColor(telemetry);

            if (corLida == Teste_colorsensor.DetectedColor.blue
                    || corLida == Teste_colorsensor.DetectedColor.red) {
                posicaoservolan1 = 0.35;
                posicaoservolan2 = 0.75;
                velocidadeideal = 2475;

                if (corLida != ultimacorLida) {
                    timersensor = System.currentTimeMillis();
                    ultimacorLida = corLida;
                }

            } else if (corLida == Teste_colorsensor.DetectedColor.yellow) {
                posicaoservolan1 = 0.65;
                posicaoservolan2 = 0.3;
                velocidadeideal = 2350;

                if (corLida != ultimacorLida) {
                    timersensor = System.currentTimeMillis();
                    ultimacorLida = corLida;
                }
            }
        }
        telemetry.addData("velocidadeideal", velocidadeideal);
        telemetry.addData("velocidade atual", mecanismos.getRPM());
        telemetry.addData("status", statuslancador);
        telemetry.addData("posicao robo", "X: %.1f Y: %.1f", xRobo, yRobo);
        telemetry.addData("heading robo (graus)", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("PosicaoCrema1", posicaoservolan1);
        telemetry.addData("PosicaoCrema2", posicaoservolan2);
        telemetry.addData("ServoRampa", posicaoRampa);
        telemetry.addData("alvo torreta", torreta.getTargetGoal());
        telemetry.addData("angulo alvo torreta", torreta.getTargetAngleDegrees());
        telemetry.addData("angulo comando torreta", torreta.getCommandedAngleDegrees());
        telemetry.addData("angulo atual torreta", torreta.getCurrentAngleDegrees());
        telemetry.addData("encoder torreta", torreta.getCurrentEncoderPosition());
        telemetry.addData("mira alcançavel", torreta.isTargetReachable());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (torreta != null) {
            torreta.stop();
        }
    }
}
package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;

@TeleOp(name = "Pedro 3 - Calibrar Encoder IMU", group = "Pedro")
public class Tuning extends OpMode {

    private DriveEncoderImuLocalizer localizer;
    private DcMotorEx[] motors;

    private final DcMotor.RunMode[] oldMode = new DcMotor.RunMode[4];
    private final DcMotor.ZeroPowerBehavior[] oldZero = new DcMotor.ZeroPowerBehavior[4];
    private final int[] origin = new int[4];

    private int mode = 0;
    private double distanceCm = 100;
    private boolean prevA, prevB, prevX, prevY, prevUp, prevDown;

    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                h -> new DriveEncoderImuLocalizer(h),
                h -> new Mecanum(h, Constants.drivetrainConfig));
    }

    @Override
    public void init() {
        motors = new DcMotorEx[] {
                hardwareMap.get(DcMotorEx.class, "frontLeft"),
                hardwareMap.get(DcMotorEx.class, "frontRight"),
                hardwareMap.get(DcMotorEx.class, "backLeft"),
                hardwareMap.get(DcMotorEx.class, "backRight")
        };

        for (int i = 0; i < motors.length; i++) {
            oldMode[i] = motors[i].getMode();
            oldZero[i] = motors[i].getZeroPowerBehavior();
            motors[i].setPower(0);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        localizer = new DriveEncoderImuLocalizer(hardwareMap);

        telemetry.addLine("Calibracao MANUAL: empurre o robo com a mao.");
        telemetry.addLine("B: frente | X: esquerda | Y: giro | A: zerar");
        telemetry.addLine("D-pad cima/baixo: alterar distancia real.");
    }

    @Override
    public void start() {
        zeroTest();
    }

    private void zeroTest() {
        localizer.reset();
        for (int i = 0; i < motors.length; i++) {
            origin[i] = motors[i].getCurrentPosition();
        }
    }

    @Override
    public void loop() {
        localizer.update();

        boolean a = gamepad1.a;
        boolean b = gamepad1.b;
        boolean x = gamepad1.x;
        boolean y = gamepad1.y;
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;

        boolean changed = (b && !prevB) || (x && !prevX) || (y && !prevY);

        if (b && !prevB) mode = 0;
        if (x && !prevX) mode = 1;
        if (y && !prevY) mode = 2;
        if ((a && !prevA) || changed) zeroTest();

        if (up && !prevUp) distanceCm += 10;
        if (down && !prevDown) distanceCm = Math.max(10, distanceCm - 10);

        Pose p = localizer.pose();

        telemetry.addData("Modo", mode == 0 ? "FRENTE" : mode == 1 ? "ESQUERDA" : "GIRO");
        telemetry.addLine("B frente | X esquerda | Y giro | A zera");
        telemetry.addData("Distancia REAL (cm)", distanceCm);
        telemetry.addData("X / Y (cm)", "%.2f / %.2f", p.x() * 2.54, p.y() * 2.54);
        telemetry.addData("Heading (graus)", "%.2f", Math.toDegrees(p.heading()));
        telemetry.addData("Giro acumulado (graus)", "%.2f", Math.toDegrees(localizer.getTotalHeading()));

        telemetry.addData("Ticks FL / FR", "%d / %d", motors[0].getCurrentPosition() - origin[0], motors[1].getCurrentPosition() - origin[1]);
        telemetry.addData("Ticks BL / BR", "%d / %d", motors[2].getCurrentPosition() - origin[2], motors[3].getCurrentPosition() - origin[3]);

        if (mode != 2) {
            double measured = mode == 0 ? p.x() : p.y();
            double factor = mode == 0 ? Constants.FORWARD_INCHES_PER_TICK : Constants.LATERAL_INCHES_PER_TICK;

            telemetry.addLine("Empurre a distancia REAL, sem girar, e pare.");

            if (measured > 1.0) {
                telemetry.addData("Campo em Constants", mode == 0 ? "FORWARD_INCHES_PER_TICK" : "LATERAL_INCHES_PER_TICK");
                telemetry.addData("Valor APOS terminar", "%.9f", factor * (distanceCm / 2.54) / measured);
            } else {
                telemetry.addLine("Aguardando deslocamento positivo.");
            }

        } else {
            telemetry.addLine("90 graus anti-horario deve indicar aproximadamente +90.");
            telemetry.addLine("Uma volta completa deve indicar aproximadamente +360.");
        }

        prevA = a;
        prevB = b;
        prevX = x;
        prevY = y;
        prevUp = up;
        prevDown = down;
    }

    @Override
    public void stop() {
        if (motors == null) return;
        for (int i = 0; i < motors.length; i++) {
            motors[i].setPower(0);
            if (oldZero[i] != null) motors[i].setZeroPowerBehavior(oldZero[i]);
            if (oldMode[i] != null) motors[i].setMode(oldMode[i]);
        }
    }

}
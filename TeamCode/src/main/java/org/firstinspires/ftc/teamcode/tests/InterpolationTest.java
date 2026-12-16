package org.firstinspires.ftc.teamcode.tests;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.RobotLog;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.OptionalDouble;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.constants.GamepadConstants;
import org.firstinspires.ftc.teamcode.constants.InterpolationConstants;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.utils.LinearInterpolation;
import org.firstinspires.ftc.teamcode.utils.MathUtils;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp(name = "InterpolationTest", group = "Calibração")
public final class InterpolationTest extends LinearOpMode {
    private static final String LOG_TAG = "BeedrillInterpolation";

    @Override
    public void runOpMode() throws InterruptedException {
        GamepadEx pilot = new GamepadEx(gamepad1);
        DcMotorEx encoder = hardwareMap.tryGet(DcMotorEx.class, ShooterConstants.MOTOR_NAME);
        List<String> records = new ArrayList<>();
        LinearInterpolation table = loadTable();
        double entered = InterpolationConstants.ENTRY_START_RPM;
        long lastPublished = 0;
        long lastSampleTime = 0;
        String recordStatus = "Aguardando registro";

        try (VisionSubsystem vision = new VisionSubsystem(hardwareMap, time -> Double.NaN)) {
            telemetry.addLine("Calibração de distância sem acionamento dos mecanismos");
            telemetry.update();
            waitForStart();
            pilot.readButtons();
            while (opModeIsActive()) {
                long now = System.nanoTime();
                vision.poll(now);
                AprilTagDetection tag = vision.observation(now);
                pilot.readButtons();
                if (pilot.wasJustPressed(GamepadConstants.CALIBRATION_ADD)) entered += InterpolationConstants.ENTRY_STEP_RPM;
                if (pilot.wasJustPressed(GamepadConstants.CALIBRATION_SUBTRACT)) entered -= InterpolationConstants.ENTRY_STEP_RPM;
                entered = MathUtils.clamp(entered, InterpolationConstants.ENTRY_MIN_RPM,
                    InterpolationConstants.ENTRY_MAX_RPM);

                boolean record = pilot.wasJustPressed(GamepadConstants.CALIBRATION_RECORD);
                double measured = record || now - lastPublished >= InterpolationConstants.TELEMETRY_PERIOD_NS
                    ? readRPM(encoder) : Double.NaN;
                if (record) {
                    if (tag == null || tag.frameAcquisitionNanoTime <= lastSampleTime) {
                        recordStatus = "Aguardando um novo quadro válido";
                    } else if (records.size() >= InterpolationConstants.MAX_SAMPLES) {
                        recordStatus = "Limite de registros atingido";
                    } else {
                        lastSampleTime = tag.frameAcquisitionNanoTime;
                        String row = String.format(Locale.ROOT, "%.3f,%.1f,%.2f,%d,%.2f,%d",
                            tag.ftcPose.range, entered, measured, tag.id, tag.decisionMargin, lastSampleTime);
                        records.add(row);
                        recordStatus = row;
                        RobotLog.ii(LOG_TAG, row);
                    }
                }
                if (now - lastPublished >= InterpolationConstants.TELEMETRY_PERIOD_NS) {
                    lastPublished = now;
                    telemetry.addData("Câmera", "%s %s", vision.status(), vision.fault());
                    if (tag != null) {
                        telemetry.addData("Tag / distância (cm) / qualidade", "%d / %.2f / %.1f",
                            tag.id, tag.ftcPose.range, tag.decisionMargin);
                        OptionalDouble suggested = table == null ? OptionalDouble.empty()
                            : table.interpolate(tag.ftcPose.range);
                        telemetry.addData("Tabela", suggested.isPresent()
                            ? String.format(Locale.ROOT, "%.1f RPM", suggested.getAsDouble()) : "Sem ponto aplicável");
                    }
                    telemetry.addData("RPM editado / medido", "%.0f / %.1f", entered, measured);
                    telemetry.addData("Registros / último", "%d / %s", records.size(), recordStatus);
                    telemetry.addLine("D-pad ajusta RPM. A registra. STOP salva o CSV do ensaio.");
                    telemetry.update();
                }
                idle();
            }
        } finally {
            saveRecords(records);
        }
    }

    private LinearInterpolation loadTable() {
        if (InterpolationConstants.EXPERIMENTAL_POINTS.length == 0) return null;
        try {
            return new LinearInterpolation(InterpolationConstants.EXPERIMENTAL_POINTS);
        } catch (IllegalArgumentException e) {
            RobotLog.ee(LOG_TAG, "Tabela inválida: " + e.getMessage());
            return null;
        }
    }

    private static double readRPM(DcMotorEx encoder) {
        if (encoder == null) return Double.NaN;
        try {
            return encoder.getVelocity() * 60 / ShooterConstants.MOTOR_TICKS_PER_REV;
        } catch (RuntimeException e) {
            return Double.NaN;
        }
    }

    private void saveRecords(List<String> records) {
        if (records.isEmpty()) return;
        try {
            File dir = AppUtil.ROBOT_DATA_DIR;
            if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Pasta de dados indisponível");
            File csv = File.createTempFile("beedrill-interpolation-", ".csv", dir);
            try (BufferedWriter writer = new BufferedWriter(new FileWriter(csv))) {
                writer.write("distancia_cm,rpm_informado,rpm_medido,tag_id,decision_margin,captura_ns");
                writer.newLine();
                for (String row : records) {
                    writer.write(row);
                    writer.newLine();
                }
            }
            RobotLog.ii(LOG_TAG, "Dados salvos em " + csv.getAbsolutePath());
        } catch (IOException | SecurityException e) {
            RobotLog.ee(LOG_TAG, "Falha ao salvar o CSV. Pares disponíveis no log: " + e.getMessage());
        }
    }
}

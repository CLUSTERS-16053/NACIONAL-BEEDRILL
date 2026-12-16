package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Size;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.List;
import java.util.function.LongToDoubleFunction;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.constants.ArenaConstants;
import org.firstinspires.ftc.teamcode.constants.VisionConstants;
import org.firstinspires.ftc.teamcode.localization.Pose2D;
import org.firstinspires.ftc.teamcode.localization.VisionMeasurement;
import org.firstinspires.ftc.teamcode.utils.MathUtils;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

public final class VisionSubsystem extends SubsystemBase implements AutoCloseable {
    private final LongToDoubleFunction turretAngleAt;
    private AprilTagProcessor processor;
    private VisionPortal portal;
    private AprilTagDetection observation;
    private VisionMeasurement measurement;
    private long lastFrame, lastDetection;
    private int rejectedGlobal;
    private String tags = "—";
    private String status = "Inicializando";
    private String fault = "";
    private String globalStatus = "Aguardando observação";

    public VisionSubsystem(HardwareMap map, LongToDoubleFunction turretAngleAt) {
        this.turretAngleAt = turretAngleAt;
        try {
            AprilTagProcessor.Builder builder = new AprilTagProcessor.Builder()
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(tagLibrary())
                .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                .setDrawTagOutline(false)
                .setDrawTagID(false);
            if (VisionConstants.OVERRIDE_INTRINSICS) {
                builder.setLensIntrinsics(VisionConstants.FX, VisionConstants.FY,
                    VisionConstants.CX, VisionConstants.CY);
            }
            if (VisionConstants.mountCalibrated()) {
                builder.setCameraPose(new Position(DistanceUnit.CM, VisionConstants.CAMERA_RIGHT_CM,
                    VisionConstants.CAMERA_FORWARD_CM, VisionConstants.CAMERA_UP_CM, 0),
                    new YawPitchRollAngles(AngleUnit.DEGREES, VisionConstants.CAMERA_YAW_DEG,
                        VisionConstants.CAMERA_PITCH_DEG, VisionConstants.CAMERA_ROLL_DEG, 0));
            }
            processor = builder.build();
            processor.setDecimation(VisionConstants.DECIMATION);
            portal = new VisionPortal.Builder()
                .setCamera(map.get(WebcamName.class, VisionConstants.CAMERA_NAME))
                .setCameraResolution(new Size(VisionConstants.WIDTH, VisionConstants.HEIGHT))
                .enableLiveView(false)
                .addProcessor(processor)
                .build();
        } catch (RuntimeException | LinkageError e) {
            fault = "Inicialização da câmera: " + e.getMessage();
            status = "Indisponível";
        }
    }

    private static AprilTagLibrary tagLibrary() {
        AprilTagLibrary.Builder library = new AprilTagLibrary.Builder();
        for (int id = VisionConstants.BIOBUZZ_FIRST_ID; id <= VisionConstants.BIOBUZZ_LAST_ID; id++) {
            library.addTag(id, "BIOBUZZ célula " + id, VisionConstants.BIOBUZZ_TAG_INCHES, DistanceUnit.INCH);
        }
        for (VisionConstants.FixedTag tag : VisionConstants.FIXED_TAGS) {
            if (VisionConstants.isBioBuzzTag(tag.id) || tag.id < 0 || tag.id > 586
                    || !(tag.sizeCm > 0) || !Double.isFinite(tag.sizeCm)
                    || !Float.isFinite(tag.x) || !Float.isFinite(tag.y) || !Float.isFinite(tag.z)) {
                throw new IllegalArgumentException("Âncora fixa inválida: " + tag.id);
            }
            Quaternion rotation = new Quaternion(tag.w, tag.qx, tag.qy, tag.qz, 0);
            if (Math.abs(rotation.magnitude() - 1) > 0.01 || !Float.isFinite(rotation.magnitude())) {
                throw new IllegalArgumentException("Quatérnio inválido: " + tag.id);
            }
            library.addTag(tag.id, "Âncora fixa " + tag.id, tag.sizeCm,
                new VectorF(tag.x, tag.y, tag.z), DistanceUnit.CM, rotation.normalized());
        }
        return library.build();
    }

    public void poll(long now) {
        measurement = null;
        if (portal == null || !fault.isEmpty()) return;
        try {
            VisionPortal.CameraState state = portal.getCameraState();
            status = state.name();
            if (state != VisionPortal.CameraState.STREAMING) {
                observation = null;
                tags = "—";
                return;
            }
            List<AprilTagDetection> frame = processor.getFreshDetections();
            if (frame == null) return;
            tags = "—";
            observation = null;
            globalStatus = "Sem referência absoluta válida";
            if (frame.isEmpty()) return;

            long capture = frame.get(0).frameAcquisitionNanoTime;
            if (capture <= lastFrame) return;
            lastFrame = capture;
            lastDetection = capture;
            if (!fresh(capture, now)) return;

            StringBuilder ids = new StringBuilder();
            double bestGlobalScore = Double.NEGATIVE_INFINITY;
            for (AprilTagDetection candidate : frame) {
                if (ids.length() > 0) ids.append(", ");
                ids.append(candidate.id);
                if (relativeValid(candidate) && (observation == null
                        || candidate.decisionMargin > observation.decisionMargin)) {
                    observation = candidate;
                }

                VisionMeasurement global = globalMeasurement(candidate);
                if (global == null) {
                    rejectedGlobal++;
                } else if (candidate.decisionMargin > bestGlobalScore) {
                    measurement = global;
                    bestGlobalScore = candidate.decisionMargin;
                    globalStatus = "Pose absoluta disponível";
                }
            }
            tags = ids.toString();
            if (measurement == null && observation != null && VisionConstants.isBioBuzzTag(observation.id)) {
                globalStatus = "Célula móvel, leitura relativa";
            }
        } catch (RuntimeException | LinkageError e) {
            fault = "Processamento da câmera: " + e.getMessage();
            measurement = null;
            observation = null;
        }
    }

    private VisionMeasurement globalMeasurement(AprilTagDetection tag) {
        if (VisionConstants.isBioBuzzTag(tag.id) || !VisionConstants.mountCalibrated()
                || !relativeValid(tag) || tag.robotPose == null) return null;

        Position position = tag.robotPose.getPosition().toUnit(DistanceUnit.CM);
        YawPitchRollAngles angles = tag.robotPose.getOrientation();
        double x = position.x;
        double y = position.y;
        // O yaw retornado pelo SDK tem zero em +Y; a pose Beedrill tem zero em +X.
        double yaw = angles.getYaw(AngleUnit.RADIANS) + Math.PI / 2;
        if (!(Math.abs(position.z) <= VisionConstants.MAX_GLOBAL_ABS_Z_CM)
                || !(Math.abs(angles.getPitch(AngleUnit.DEGREES)) <= VisionConstants.MAX_GLOBAL_ABS_PITCH_ROLL_DEG)
                || !(Math.abs(angles.getRoll(AngleUnit.DEGREES)) <= VisionConstants.MAX_GLOBAL_ABS_PITCH_ROLL_DEG)) {
            return null;
        }

        if (VisionConstants.MOUNT == VisionConstants.Mount.TURRET) {
            double angle = turretAngleAt.applyAsDouble(tag.frameAcquisitionNanoTime);
            if (!Double.isFinite(angle)) return null;
            yaw -= Math.toRadians(VisionConstants.TURRET_ZERO_YAW_DEG + VisionConstants.TURRET_YAW_SIGN * angle);
            x -= VisionConstants.PIVOT_FORWARD_CM * Math.cos(yaw) + VisionConstants.PIVOT_RIGHT_CM * Math.sin(yaw);
            y -= VisionConstants.PIVOT_FORWARD_CM * Math.sin(yaw) - VisionConstants.PIVOT_RIGHT_CM * Math.cos(yaw);
        }

        double margin = VisionConstants.GLOBAL_BOUNDARY_MARGIN_CM;
        if (!Double.isFinite(yaw) || !(x >= -margin && x <= ArenaConstants.FIELD_SIZE_CM + margin)
                || !(y >= -margin && y <= ArenaConstants.FIELD_SIZE_CM + margin)) return null;
        double distanceMeters = tag.ftcPose.range / 100;
        double noiseScale = (1 + VisionConstants.RANGE_NOISE_PER_METER_SQUARED * distanceMeters * distanceMeters)
            * Math.max(1.0, 2 * VisionConstants.MIN_DECISION_MARGIN / tag.decisionMargin);
        Pose2D pose = new Pose2D(x, y, Math.toDegrees(MathUtils.wrapRadians(yaw)));
        return new VisionMeasurement(tag.frameAcquisitionNanoTime, pose,
            VisionConstants.BASE_POSITION_STD_CM * noiseScale,
            Math.toRadians(VisionConstants.BASE_HEADING_STD_DEG) * noiseScale);
    }

    private static boolean relativeValid(AprilTagDetection tag) {
        return tag.hamming == 0 && Float.isFinite(tag.decisionMargin)
            && tag.decisionMargin >= VisionConstants.MIN_DECISION_MARGIN
            && tag.ftcPose != null && Double.isFinite(tag.ftcPose.x) && Double.isFinite(tag.ftcPose.y)
            && Double.isFinite(tag.ftcPose.z) && Double.isFinite(tag.ftcPose.yaw)
            && tag.ftcPose.range >= VisionConstants.MIN_RANGE_CM && tag.ftcPose.range <= VisionConstants.MAX_RANGE_CM;
    }

    private static boolean fresh(long capture, long now) {
        return capture > 0 && capture <= now && (now - capture) * 1e-9 <= VisionConstants.MAX_RELATIVE_AGE_SECONDS;
    }

    public AprilTagDetection observation(long now) {
        return observation != null && fresh(observation.frameAcquisitionNanoTime, now) ? observation : null;
    }

    public VisionMeasurement measurement() { return measurement; }
    public long lastDetection() { return lastDetection; }
    public int rejectedGlobal() { return rejectedGlobal; }
    public String tags() { return tags; }
    public String status() { return status; }
    public String fault() { return fault; }
    public String globalStatus() { return globalStatus; }

    @Override
    public void close() {
        VisionPortal current = portal;
        portal = null;
        observation = null;
        measurement = null;
        if (current == null) return;
        try {
            current.close();
        } catch (RuntimeException e) {
            fault = "Encerramento da câmera: " + e.getMessage();
        }
    }
}

package org.firstinspires.ftc.teamcode.sensors;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.constants.DriveConstants;

public final class RobotIMU {
    private final IMU imu;

    public RobotIMU(HardwareMap hardwareMap) {
        imu = hardwareMap.get(IMU.class, DriveConstants.IMU_NAME);
        if (!imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                DriveConstants.HUB_LOGO, DriveConstants.HUB_USB)))) {
            throw new IllegalStateException("Falha ao inicializar a IMU");
        }
    }

    public double getYawRadians() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }
}

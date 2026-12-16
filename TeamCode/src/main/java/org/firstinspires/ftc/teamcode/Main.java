package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Main TeleOp Nacional")
public final class Main extends CommandOpMode {
    private RobotContainer robot;

    @Override
    public void initialize() {
        reset();
        robot = new RobotContainer(hardwareMap, telemetry, gamepad1, gamepad2);
    }

    @Override
    public void runOpMode() {
        try {
            initialize();
            while (opModeInInit()) {
                robot.initLoop(System.nanoTime());
                idle();
            }
            if (isStopRequested()) return;
            robot.start(System.nanoTime());
            while (opModeIsActive()) {
                long now = System.nanoTime();
                if (robot.beforeLoop(now)) super.run();
                robot.publish(now);
            }
        } finally {
            try {
                if (robot != null) robot.shutdown();
            } finally {
                reset();
            }
        }
    }
}

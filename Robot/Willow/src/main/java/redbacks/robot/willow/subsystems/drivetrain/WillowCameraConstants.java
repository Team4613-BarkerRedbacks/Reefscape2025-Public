package redbacks.robot.willow.subsystems.drivetrain;

import arachne4.lib.Constants.RobotConstants;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import redbacks.robot.archetype.dualcamera.subsystems.drivetrain.DualCameraConstants;
import redbacks.robot.willow.Willow;

@RobotConstants(Willow.class)
public class WillowCameraConstants implements DualCameraConstants {
    @Override
    public String inputsLoggingKey() {
        return CAMERA_INPUTS_LOGGING_KEY;
    }
    static final String CAMERA_INPUTS_LOGGING_KEY = "Camera";

    @Override
    public Pose3d leftCameraOffsetFromRobot() {
        return LEFT_CAMERA_OFFSET_FROM_ROBOT;
    }
    public static final Pose3d LEFT_CAMERA_OFFSET_FROM_ROBOT = new Pose3d(
        new Translation3d(Units.Meters.of(0.26606), Units.Meters.of(0.23601), Units.Meters.of(0.22774 + 0.024 + 0.0156)),
        new Rotation3d(0, Math.toRadians(10), Math.toRadians(-25)));

    @Override
    public Pose3d rightCameraOffsetFromRobot() {
        return RIGHT_CAMERA_OFFSET_FROM_ROBOT;
    }
    public static final Pose3d RIGHT_CAMERA_OFFSET_FROM_ROBOT = new Pose3d(
        new Translation3d(Units.Meters.of(0.26606), Units.Meters.of(-0.23601), Units.Meters.of(0.22774 + 0.024 + 0.0156)),
        new Rotation3d(0, Math.toRadians(8), Math.toRadians(25)));

    @Override
    public Angle horizontalFov() {
        return HORIZONTAL_CAMERA_FOV;
    }
    static final Angle HORIZONTAL_CAMERA_FOV = Units.Degrees.of(80);

    @Override
    public double poseStdDevMetres() {
        return POSE_STD_DEV_METRES;
    }
    static final double POSE_STD_DEV_METRES = 1;
}

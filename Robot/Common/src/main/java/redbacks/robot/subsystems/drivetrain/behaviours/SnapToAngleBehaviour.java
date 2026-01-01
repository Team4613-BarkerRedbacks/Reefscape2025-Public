package redbacks.robot.subsystems.drivetrain.behaviours;

import java.util.function.Supplier;
import arachne4.lib.Constants;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import redbacks.robot.CommonConstants;
import redbacks.robot.subsystems.drivetrain.DrivetrainConstants;
import redbacks.robot.subsystems.drivetrain.DrivetrainIO;

public class SnapToAngleBehaviour extends OrbitStyleRotationBehaviour {
    private static final DrivetrainConstants CONSTANTS = Constants.get(DrivetrainConstants.class);

    private final ProfiledPIDController rotationController = CONSTANTS.getTeleopRotationalPid()
        .createController(CommonConstants.LOOP_PERIOD);

    private final Supplier<Rotation2d> targetAngle;

    public SnapToAngleBehaviour(DrivetrainIO io, Supplier<Rotation2d> targetAngle) {
        super(io);

        this.targetAngle = targetAngle;
        this.rotationController.enableContinuousInput(-Math.PI, Math.PI);
    }

    public SnapToAngleBehaviour(DrivetrainIO io, Rotation2d targetAngle) {
        this(io, () -> targetAngle);
    }

    @Override
    public void onEnterMode() {
        super.onEnterMode();

        rotationController.reset(
            io.inputs.position.getRotation().getRadians(),
            io.inputs.velocityMetresAndRadiansPerSec.omegaRadiansPerSecond);

        rotationController.setGoal(targetAngle.get().getRadians());
    }

    @Override
    protected double getAutomaticRotationRadiansPerSecond(double commandedLinearMetersPerSecondX, double commandedLinearMetersPerSecondY) {
        Rotation2d currentTarget = targetAngle.get();

        io.logTargetPosition(new Pose2d(io.inputs.position.getTranslation(), currentTarget));

        return rotationController.calculate(io.inputs.position.getRotation().getRadians(), currentTarget.getRadians());
    }
}

package redbacks.robot.subsystems.drivetrain.behaviours;

import java.util.function.Supplier;
import arachne4.lib.Constants;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import redbacks.robot.CommonConstants;
import redbacks.robot.subsystems.drivetrain.DrivetrainConstants;
import redbacks.robot.subsystems.drivetrain.DrivetrainIO;

public class AimAtPointBehaviour extends OrbitStyleRotationBehaviour {
    private static final DrivetrainConstants CONSTANTS = Constants.get(DrivetrainConstants.class);

    private final ProfiledPIDController rotationController = CONSTANTS.getTeleopRotationalPid()
        .createController(CommonConstants.LOOP_PERIOD);

    private final Supplier<Translation2d> targetPointSupplier;

    public AimAtPointBehaviour(DrivetrainIO io, Supplier<Translation2d> targetPointSupplier) {
        super(io);

        this.rotationController.enableContinuousInput(-Math.PI, Math.PI);

        this.targetPointSupplier = targetPointSupplier;
    }

    public AimAtPointBehaviour(DrivetrainIO io, Translation2d targetPoint) {
        this(io, () -> targetPoint);
    }

    @Override
    public void onEnterMode() {
        super.onEnterMode();

        rotationController.reset(
            io.inputs.position.getRotation().getRadians(),
            io.inputs.velocityMetresAndRadiansPerSec.omegaRadiansPerSecond);
    }

    @Override
    protected double getAutomaticRotationRadiansPerSecond(double commandedLinearMetersPerSecondX, double commandedLinearMetersPerSecondY) {
        Translation2d offsetToPoint = targetPointSupplier.get().minus(io.inputs.position.getTranslation());

        Rotation2d targetAngle = offsetToPoint.getAngle();

        double rateOfAngularChange = (-commandedLinearMetersPerSecondX * targetAngle.getSin()
            + commandedLinearMetersPerSecondY * targetAngle.getCos())
            / offsetToPoint.getNorm();

        double automaticRotationSpeedRadians = rotationController.calculate(
            io.inputs.position.getRotation().getRadians(),
            targetAngle.getRadians())
            - rateOfAngularChange;

        SmartDashboard.putNumber("Target angle", targetAngle.getDegrees());
        SmartDashboard.putNumber("Rate of angular change", Math.toDegrees(rateOfAngularChange));

        io.logTargetPosition(new Pose2d(io.inputs.position.getTranslation(), targetAngle));

        return automaticRotationSpeedRadians;
    }

    @Override
    public void onLeaveMode() {
        io.logTargetPosition(null);
    }

    public Distance getDistanceToTarget() {
        return Units.Meters.of(io.inputs.position.getTranslation().getDistance(targetPointSupplier.get()));
    }
}

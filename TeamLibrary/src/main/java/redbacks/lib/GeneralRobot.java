package redbacks.lib;

import arachne4.lib.math.geometry.FieldCoordinateSystem.CoordinateConvention;
import arachne4.lib.math.geometry.Rotation2dWithCoordinateConvention;
import arachne4.lib.scheduler.SchedulerProvider;
import arachne4.lib.subsystems.Subsystem;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import redbacks.lib.hardware.vision.limelight.Limelight3G.AngularPositionAndVelocity;

public abstract class GeneralRobot extends Subsystem {
    public GeneralRobot(SchedulerProvider schedulerProvider) {
        super(schedulerProvider);
    }

    public abstract CoordinateConvention getCoordinateConvention();

    public abstract Pose2d getPosition();
    public abstract ChassisSpeeds getFieldRelativeVelocity();

    public Translation2d getTranslation() {
        return getPosition().getTranslation();
    }

    public Rotation2d getRotation() {
        return getPosition().getRotation();
    }

    public AngularPositionAndVelocity getYawPositionAndVelocity() {
        return new AngularPositionAndVelocity(
            new Rotation2dWithCoordinateConvention(getCoordinateConvention(), getRotation()),
            Units.RadiansPerSecond.of(getFieldRelativeVelocity().omegaRadiansPerSecond));
    }
}

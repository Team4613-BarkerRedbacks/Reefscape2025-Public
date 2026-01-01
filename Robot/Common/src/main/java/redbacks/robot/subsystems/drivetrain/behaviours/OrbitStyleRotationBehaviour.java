package redbacks.robot.subsystems.drivetrain.behaviours;

import arachne4.lib.Constants;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import redbacks.robot.subsystems.drivetrain.DrivetrainConstants;
import redbacks.robot.subsystems.drivetrain.DrivetrainIO;

public abstract class OrbitStyleRotationBehaviour extends DrivetrainBehaviour {
    private static final DrivetrainConstants CONSTANTS = Constants.get(DrivetrainConstants.class);

    protected OrbitStyleRotationBehaviour(DrivetrainIO io) {
        super(io);
    }

    @Override
    public final void acceptDriverInputs(double forward, double left, double rotate) {
        double linearVelocityMetresX = CONSTANTS.getMaxLinearVelocity().times(forward).in(Units.MetersPerSecond);
        double linearVelocityMetresY = CONSTANTS.getMaxLinearVelocity().times(left).in(Units.MetersPerSecond);

        double manualRotationSpeedRadians = rotate * CONSTANTS.getLinearSpeedToRotationalMaxSpeed()
            .get(Units.MetersPerSecond.of(Math.hypot(linearVelocityMetresX, linearVelocityMetresY)))
            .in(Units.RadiansPerSecond);

        double manualRotationPercentage = Math.abs(rotate);

        io.driveWithVelocity(
            ChassisSpeeds.fromFieldRelativeSpeeds(
                linearVelocityMetresX,
                linearVelocityMetresY,
                manualRotationPercentage * manualRotationSpeedRadians
                    + (1 - manualRotationPercentage) * getAutomaticRotationRadiansPerSecond(linearVelocityMetresX, linearVelocityMetresY),
                io.inputs.position.getRotation()));
    }

    @Override
    public void onLeaveMode() {
        io.logTargetPosition(null);
    }

    protected abstract double getAutomaticRotationRadiansPerSecond(
            double commandedLinearMetersPerSecondX,
            double commandedLinearMetersPerSecondY);
}

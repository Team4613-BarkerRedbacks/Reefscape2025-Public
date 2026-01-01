package redbacks.robot.archetype.armbased.subsystems.arm;

import org.littletonrobotics.junction.AutoLog;
import arachne4.lib.Constants;
import arachne4.lib.scheduler.Scheduler;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import redbacks.lib.io.InputsProvider;
import redbacks.lib.math.characteristics.MotionConstraints.AngularMotionConstraints;

public abstract class ArmIO extends InputsProvider<ArmInputsAutoLogged> {
    private static final ArmConstants CONSTANTS = Constants.get(ArmConstants.class);

    @AutoLog
    public static class ArmInputs {
        public Angle highJoint = Units.Radians.zero();
        public Angle lowJoint = Units.Radians.zero();
        public Angle encoderHighJoint = Units.Radians.zero();

        public AngularVelocity highJointVelocity = Units.RadiansPerSecond.zero();
    }

    public ArmIO(Scheduler scheduler) {
        super(scheduler, CONSTANTS.inputsLoggingKey(), new ArmInputsAutoLogged());
    }

    public abstract void updateInputs();
    public abstract void setHighAngleTarget(Angle angle);
    public abstract void setLowAngleTarget(Angle angle);

    public abstract void configLowMotionMagic(AngularMotionConstraints motionConstraints);
    public abstract void configHighMotionMagic(AngularMotionConstraints motionConstraints);

    public abstract void resetOffEncoders();

    public static class Empty extends ArmIO {
        public Empty(Scheduler scheduler) {
            super(scheduler);
        }

        @Override
        public void updateInputs() {}

        @Override
        public void setHighAngleTarget(Angle angle) {}

        @Override
        public void setLowAngleTarget(Angle angle) {}

        @Override
        public void configLowMotionMagic(AngularMotionConstraints motionConstraints) {}

        @Override
        public void configHighMotionMagic(AngularMotionConstraints motionConstraints) {}

        @Override
        public void resetOffEncoders() {}
    }
}

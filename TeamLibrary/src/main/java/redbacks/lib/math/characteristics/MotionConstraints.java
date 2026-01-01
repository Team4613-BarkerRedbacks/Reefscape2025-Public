package redbacks.lib.math.characteristics;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.units.AngleUnit;
import edu.wpi.first.units.DistanceUnit;
import edu.wpi.first.units.Unit;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import redbacks.lib.hardware.motor.ctre.SmartTalonFx;

public interface MotionConstraints<U extends Unit> {
    public static record LinearMotionConstraints(LinearVelocity velocity, LinearAcceleration acceleration) {
        public TrapezoidProfile.Constraints createTrapezoidConstraints(DistanceUnit unit) {
            return new TrapezoidProfile.Constraints(
                velocity.in(unit.per(Units.Second)),
                acceleration.in(unit.per(Units.Second).per(Units.Second)));
        }
    }

    public static record AngularMotionConstraints(AngularVelocity velocity, AngularAcceleration acceleration) {
        public TrapezoidProfile.Constraints createTrapezoidConstraints(AngleUnit unit) {
            return new TrapezoidProfile.Constraints(
                velocity.in(unit.per(Units.Second)),
                acceleration.in(unit.per(Units.Second).per(Units.Second)));
        }

        public MotionMagicConfigs createMotionMagicConfigs(GearRatio gearRatio) {
            return new MotionMagicConfigs()
                .withMotionMagicCruiseVelocity(SmartTalonFx.getVelocityForConfig(velocity, gearRatio))
                .withMotionMagicAcceleration(SmartTalonFx.getAccelerationForConfig(acceleration, gearRatio));
        }
    }
}

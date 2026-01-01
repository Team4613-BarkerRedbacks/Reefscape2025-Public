package redbacks.lib.hardware.motor;

import java.util.Optional;
import edu.wpi.first.units.measure.Angle;
import redbacks.lib.math.characteristics.MotionConstraints.AngularMotionConstraints;

public interface SmartRotationalMotor extends SmartMotor {
    Angle getAngle();
    Optional<Angle> getTargetAngle();

    void setSensorAngle(Angle angle);
    void setTargetAngle(Angle angle);

    void setTargetAngle(Angle angle, double arbitraryFeedForwardPercent);

    void configMotionMagic(AngularMotionConstraints motionConstraints);
}

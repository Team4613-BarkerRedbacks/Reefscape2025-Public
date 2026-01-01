package redbacks.lib.hardware.sensor;

import arachne4.lib.math.ArachneMath;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;

public interface SmartAngleSensor {
    Angle getAngle();

    default Rotation2d getAsRotation2d() {
        return ArachneMath.toRotation2d(getAngle());
    }
}

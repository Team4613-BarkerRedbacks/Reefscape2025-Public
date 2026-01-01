package redbacks.lib.hardware.motor;

import java.util.Optional;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;

public interface SmartWheeledMotor extends SmartMotor {
    Distance getPosition();
    LinearVelocity getVelocity();

    Optional<Distance> getTargetPosition();
    Optional<LinearVelocity> getTargetVelocity();

    void setCurrentPosition(Distance position);

    void setTargetPosition(Distance position);
    void setTargetPosition(Distance position, double arbitraryFeedForwardPercent);
    void setTargetVelocity(LinearVelocity velocity);
    AngularVelocity getRawVelocity();
}

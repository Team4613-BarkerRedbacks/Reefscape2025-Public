package redbacks.lib.math.characteristics;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;

public record PidfConfig(double kP, double kI, double kD, double kF) implements ControllerFactory<PIDFController> {
    public PIDFController createController(Time loopPeriod) {
        return new PIDFController(kP, kI, kD, kF, loopPeriod.in(Units.Seconds));
    }
}

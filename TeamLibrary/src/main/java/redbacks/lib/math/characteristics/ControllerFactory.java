package redbacks.lib.math.characteristics;

import edu.wpi.first.units.measure.Time;

public interface ControllerFactory<ControllerT> {
    ControllerT createController(Time loopPeriod);
}

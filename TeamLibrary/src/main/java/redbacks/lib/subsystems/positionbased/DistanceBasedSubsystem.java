package redbacks.lib.subsystems.positionbased;

import arachne4.lib.scheduler.SchedulerProvider;
import edu.wpi.first.units.measure.Distance;
import redbacks.lib.subsystems.positionbased.PositionVisualiser.PositionVisualiserCreator;

public class DistanceBasedSubsystem<IOT extends DistanceBasedIO>
        extends PositionBasedSubsystem<IOT, DistanceBasedInputsAutoLogged, Distance> {
    public DistanceBasedSubsystem(
            String name,
            SchedulerProvider schedulerProvider,
            IOT io,
            Distance startPosition,
            PositionVisualiserCreator<Distance> visualiserCreator) {
        super(name, schedulerProvider, io, startPosition, visualiserCreator);
    }
}

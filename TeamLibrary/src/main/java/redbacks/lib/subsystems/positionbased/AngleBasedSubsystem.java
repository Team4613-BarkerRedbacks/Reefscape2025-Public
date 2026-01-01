package redbacks.lib.subsystems.positionbased;

import arachne4.lib.scheduler.SchedulerProvider;
import edu.wpi.first.units.measure.Angle;
import redbacks.lib.subsystems.positionbased.PositionVisualiser.PositionVisualiserCreator;

public abstract class AngleBasedSubsystem<IOT extends AngleBasedIO>
        extends PositionBasedSubsystem<IOT, AngleBasedInputsAutoLogged, Angle> {
    public AngleBasedSubsystem(
            String name,
            SchedulerProvider schedulerProvider,
            IOT io,
            Angle startPosition,
            PositionVisualiserCreator<Angle> visualiserCreator) {
        super(name, schedulerProvider, io, startPosition, visualiserCreator);
    }
}

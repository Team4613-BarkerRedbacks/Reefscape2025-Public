package redbacks.lib.subsystems.positionbased;

import edu.wpi.first.units.Measure;

public interface PositionBasedInputs<MeasureT extends Measure<?>> {
    MeasureT getCurrentPosition();
    MeasureT getTargetPosition();

    double convertToReadableUnits(MeasureT position);
    double convertToBaseUnits(MeasureT position);
}

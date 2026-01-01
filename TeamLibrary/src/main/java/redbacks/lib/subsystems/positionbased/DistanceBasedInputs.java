package redbacks.lib.subsystems.positionbased;

import org.littletonrobotics.junction.AutoLog;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;

@AutoLog
public class DistanceBasedInputs implements PositionBasedInputs<Distance> {
    public Distance currentPosition = Units.Meters.zero();
    public Distance targetPosition = null;

    @Override
    public Distance getCurrentPosition() {
        return currentPosition;
    }

    @Override
    public Distance getTargetPosition() {
        return targetPosition;
    }

    @Override
    public double convertToReadableUnits(Distance position) {
        return position.in(Units.Meters);
    }

    @Override
    public double convertToBaseUnits(Distance position) {
        return position.baseUnitMagnitude();
    }
}

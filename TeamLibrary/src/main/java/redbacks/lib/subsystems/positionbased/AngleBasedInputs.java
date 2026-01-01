package redbacks.lib.subsystems.positionbased;

import org.littletonrobotics.junction.AutoLog;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;

@AutoLog
public class AngleBasedInputs implements PositionBasedInputs<Angle> {
    public Angle currentPosition = Units.Radians.zero();
    public Angle targetPosition = null;

    @Override
    public Angle getCurrentPosition() {
        return currentPosition;
    }

    @Override
    public Angle getTargetPosition() {
        return targetPosition;
    }

    @Override
    public double convertToReadableUnits(Angle position) {
        return position.in(Units.Degrees);
    }

    @Override
    public double convertToBaseUnits(Angle position) {
        return position.in(Units.Radians);
    }
}

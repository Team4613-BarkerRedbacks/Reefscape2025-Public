package redbacks.lib.subsystems.positionbased;

import edu.wpi.first.units.measure.Angle;

public interface AngleBasedIO extends PositionBasedIO<AngleBasedInputsAutoLogged, Angle> {
    public static class Empty extends PositionBasedIO.Empty<AngleBasedInputsAutoLogged, Angle> implements AngleBasedIO {
        public Empty() {
            super(new AngleBasedInputsAutoLogged());
        }
    }
}

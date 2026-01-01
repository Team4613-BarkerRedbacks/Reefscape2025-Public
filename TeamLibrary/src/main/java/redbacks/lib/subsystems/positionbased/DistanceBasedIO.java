package redbacks.lib.subsystems.positionbased;

import edu.wpi.first.units.measure.Distance;

public interface DistanceBasedIO extends PositionBasedIO<DistanceBasedInputsAutoLogged, Distance> {
    public static class Empty extends PositionBasedIO.Empty<DistanceBasedInputsAutoLogged, Distance> implements DistanceBasedIO {
        public Empty() {
            super(new DistanceBasedInputsAutoLogged());
        }
    }
}

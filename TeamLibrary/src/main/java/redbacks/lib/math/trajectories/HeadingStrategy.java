package redbacks.lib.math.trajectories;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.interpolation.Interpolator;
import edu.wpi.first.math.trajectory.Trajectory;

@FunctionalInterface
public interface HeadingStrategy {
    Rotation2d getTargetHeading(Trajectory trajectory, double timeSinceStart);

    default HeadingStrategy plus(HeadingStrategy other) {
        return (trajectory, timeSinceStart) -> this.getTargetHeading(trajectory, timeSinceStart)
            .plus(other.getTargetHeading(trajectory, timeSinceStart));
    }

    public static final Interpolator<HeadingStrategy> interpolator = (start, end, t) -> (trajectory, timeSinceStart) -> {
        return Rotation2d.fromRadians(
            MathUtil.interpolate(
                start.getTargetHeading(trajectory, timeSinceStart).getRadians(),
                end.getTargetHeading(trajectory, timeSinceStart).getRadians(),
                t));
    };
}

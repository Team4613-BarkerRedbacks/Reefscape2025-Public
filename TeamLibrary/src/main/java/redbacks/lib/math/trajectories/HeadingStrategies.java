package redbacks.lib.math.trajectories;

import java.util.Map;
import java.util.function.Supplier;
import arachne4.lib.math.Interpolators;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.trajectory.Trajectory;
import redbacks.lib.GeneralRobot;

public class HeadingStrategies {
    // Heading-based
    public static HeadingStrategy fixedHeadingOf(Rotation2d target) {
        return (trajectory, timeSinceStart) -> target;
    }

    public static HeadingStrategy dynamicHeadingOf(Supplier<Rotation2d> target) {
        return (trajectory, timeSinceStart) -> target.get();
    }

    // Point-based
    public static HeadingStrategy aimAtFixedPoint(GeneralRobot robot, Translation2d targetPoint) {
        return (trajectory, timeSinceStart) -> targetPoint
            .minus(robot.getTranslation())
            .getAngle();
    }

    public static HeadingStrategy aimAtDynamicPoint(GeneralRobot robot, Supplier<Translation2d> targetPoint) {
        return (trajectory, timeSinceStart) -> targetPoint.get()
            .minus(robot.getTranslation())
            .getAngle();
    }

    // Path-based
    public static HeadingStrategy inDirectionOfPath(GeneralRobot robot) {
        return (trajectory, timeSinceStart) -> trajectory.sample(timeSinceStart).poseMeters.getRotation();
    }

    // Interpolation
    public static record HeadingStrategyInterpolationKeySupplier<InputT>(Calculate calculate, Simplify<InputT> simplify) {
        @FunctionalInterface
        public static interface Calculate {
            double calculate(Trajectory trajectory, double timeSinceStart);
        }

        @FunctionalInterface
        public static interface Simplify<InputT> {
            double simplify(InputT input);
        }
    }

    public static HeadingStrategy interpolateHeadingBetween(HeadingStrategy start, HeadingStrategy end) {
        return (trajectory, timeSinceStart) -> HeadingStrategy.interpolator
            .interpolate(start, end, timeSinceStart / trajectory.getTotalTimeSeconds())
            .getTargetHeading(trajectory, timeSinceStart);
    }

    public static <InputT> HeadingStrategy interpolateHeadingOverMap(
            HeadingStrategyInterpolationKeySupplier<InputT> mode,
            Map<InputT, HeadingStrategy> map) {
        // Generate the map once to reuse in all calls to the function
        var treeMap = Interpolators.interpolateOver(
            Interpolators.forDouble,
            HeadingStrategy.interpolator,
            map.entrySet()
                .stream()
                .map(entry -> Map.entry(mode.simplify.simplify(entry.getKey()), entry.getValue()))
                .toList());

        return (trajectory, timeSinceStart) -> treeMap
            .get(mode.calculate.calculate(trajectory, timeSinceStart))
            .getTargetHeading(trajectory, timeSinceStart);
    }
}

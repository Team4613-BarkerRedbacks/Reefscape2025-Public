package redbacks.lib.math.trajectories;

import static redbacks.lib.math.trajectories.HeadingStrategies.*;
import java.util.Map;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import redbacks.lib.GeneralRobot;
import redbacks.lib.math.trajectories.HeadingStrategies.HeadingStrategyInterpolationKeySupplier;

public class HeadingControlUtils {
    public static HeadingStrategy aimAtPoint(GeneralRobot robot, Translation2d targetPoint, boolean frontToPoint) {
        HeadingStrategy withFrontToPoint = aimAtFixedPoint(robot, targetPoint);

        return frontToPoint
            ? withFrontToPoint
            : withFrontToPoint.plus(fixedHeadingOf(Rotation2d.k180deg));
    }

    public static final HeadingStrategyInterpolationKeySupplier<Double> INTERPOLATE_ON_TIME_PERCENT(GeneralRobot robot) {
        return new HeadingStrategyInterpolationKeySupplier<>(
            (trajectory, timeSinceStart) -> timeSinceStart / trajectory.getTotalTimeSeconds(),
            (t) -> t);
    }

    public static final HeadingStrategyInterpolationKeySupplier<Translation2d> INTERPOLATE_ON_X(GeneralRobot robot) {
        return new HeadingStrategyInterpolationKeySupplier<>(
            (trajectory, timeSinceStart) -> robot.getTranslation().getX(),
            (translation) -> translation.getX());
    }

    public static final HeadingStrategyInterpolationKeySupplier<Translation2d> INTERPOLATE_ON_Y(GeneralRobot robot) {
        return new HeadingStrategyInterpolationKeySupplier<>(
            (trajectory, timeSinceStart) -> robot.getTranslation().getY(),
            (translation) -> translation.getY());
    }

    public static HeadingStrategy interpolateHeadingOnX(GeneralRobot robot, Map<Translation2d, HeadingStrategy> interpolationMap) {
        return interpolateHeadingOverMap(INTERPOLATE_ON_X(robot), interpolationMap);
    }

    public static HeadingStrategy interpolateHeadingOnY(GeneralRobot robot, Map<Translation2d, HeadingStrategy> interpolationMap) {
        return interpolateHeadingOverMap(INTERPOLATE_ON_Y(robot), interpolationMap);
    }

    public static HeadingStrategy interpolateHeadingOnX(
            GeneralRobot robot,
            Translation2d startPos,
            Rotation2d startHeading,
            Translation2d endPos,
            Rotation2d endHeading) {
        return interpolateHeadingOnX(robot, Map.of(startPos, fixedHeadingOf(startHeading), endPos, fixedHeadingOf(endHeading)));
    }

    public static HeadingStrategy interpolateHeadingOnY(
            GeneralRobot robot,
            Translation2d startPos,
            Rotation2d startHeading,
            Translation2d endPos,
            Rotation2d endHeading) {
        return interpolateHeadingOnY(robot, Map.of(startPos, fixedHeadingOf(startHeading), endPos, fixedHeadingOf(endHeading)));
    }

    public static HeadingStrategy interpolateHeadingOnX(
            GeneralRobot robot,
            Translation2d startPos,
            HeadingStrategy startStrategy,
            Translation2d endPos,
            HeadingStrategy endStrategy) {
        return interpolateHeadingOnX(robot, Map.of(startPos, startStrategy, endPos, endStrategy));
    }

    public static HeadingStrategy interpolateHeadingOnY(
            GeneralRobot robot,
            Translation2d startPos,
            HeadingStrategy startStrategy,
            Translation2d endPos,
            HeadingStrategy endStrategy) {
        return interpolateHeadingOnY(robot, Map.of(startPos, startStrategy, endPos, endStrategy));
    }
}

package redbacks.robot;

import arachne4.lib.math.geometry.FieldCoordinateSystem.CoordinateConvention;
import arachne4.lib.scheduler.Scheduler;
import arachne4.lib.scheduler.SchedulerProvider;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import redbacks.field.FieldLocations;
import redbacks.lib.GeneralRobot;

public abstract class Robot2025 extends GeneralRobot {
    private CoordinateConvention coordinateConvention = FieldLocations.COORDINATE_CONVENTIONS.in(Alliance.Red);

    public Robot2025(SchedulerProvider schedulerProvider) {
        super(schedulerProvider);

        registerHandler(
            Scheduler.PRE_EXECUTE,
            () -> DriverStation.getAlliance()
                .ifPresent(alliance -> coordinateConvention = FieldLocations.COORDINATE_CONVENTIONS.in(alliance)));
    }

    @Override
    public CoordinateConvention getCoordinateConvention() {
        return coordinateConvention;
    }

    public abstract boolean hasGamePiece();
    public abstract Objective getObjective();

    public boolean shouldAlignToTrough() {
        return getObjective() == Objective.SCORE_L1;
    }
}

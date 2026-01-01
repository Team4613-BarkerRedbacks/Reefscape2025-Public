package redbacks.robot.archetype.dualcamera;

import arachne4.lib.scheduler.SchedulerProvider;
import edu.wpi.first.units.measure.Distance;
import redbacks.robot.Robot2025;

public abstract class DualCameraRobot extends Robot2025 {
    public DualCameraRobot(SchedulerProvider schedulerProvider) {
        super(schedulerProvider);
    }

    public abstract Distance getDistanceToTarget();

    public abstract boolean isWithinArmInterpolationRange();
}

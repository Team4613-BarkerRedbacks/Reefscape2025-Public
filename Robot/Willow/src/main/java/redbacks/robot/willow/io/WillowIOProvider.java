package redbacks.robot.willow.io;

import arachne4.lib.scheduler.Scheduler;
import arachne4.lib.scheduler.SchedulerProviderBase;
import redbacks.robot.archetype.armbased.ArmBasedIOProvider;
import redbacks.robot.archetype.armbased.subsystems.arm.ArmIO;
import redbacks.robot.archetype.armbased.subsystems.arm.PoweredClimbIO;
import redbacks.robot.archetype.armbased.subsystems.intake.IntakeIO;
import redbacks.robot.archetype.dualcamera.subsystems.drivetrain.CameraIO;
import redbacks.robot.subsystems.drivetrain.DrivetrainIO;
import redbacks.robot.willow.Willow;
import redbacks.robot.willow.subsystems.candle.CandleIO;

public interface WillowIOProvider extends ArmBasedIOProvider {
    CandleIO getCandleIO();
    public static class Empty extends SchedulerProviderBase implements WillowIOProvider {
        private final Willow robot;

        public Empty(Scheduler scheduler, Willow robot) {
            super(scheduler);

            this.robot = robot;
        }

        @Override
        public DrivetrainIO getDrivetrainIO() {
            return new DrivetrainIO.Empty(getScheduler(), robot::getCoordinateConvention);
        }

        @Override
        public ArmIO getArmIO() {
            return new ArmIO.Empty(getScheduler());
        }

        @Override
        public CameraIO getCameraIO() {
            return new CameraIO.Empty(getScheduler());
        }

        @Override
        public IntakeIO getIntakeIO() {
            return new IntakeIO.Empty(getScheduler());
        }

        @Override
        public PoweredClimbIO getPoweredClimbIO() {
            return new PoweredClimbIO.Empty(getScheduler());
        }

        @Override
        public CandleIO getCandleIO() {
            return new CandleIO.Empty(getScheduler());
        }
    }
}

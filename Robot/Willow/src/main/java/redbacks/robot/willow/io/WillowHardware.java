package redbacks.robot.willow.io;

import arachne4.lib.scheduler.Scheduler;
import arachne4.lib.scheduler.SchedulerProviderBase;
import redbacks.robot.archetype.armbased.subsystems.arm.ArmIO;
import redbacks.robot.archetype.armbased.subsystems.arm.PoweredClimbHardware;
import redbacks.robot.archetype.armbased.subsystems.arm.PoweredClimbIO;
import redbacks.robot.archetype.armbased.subsystems.intake.IntakeHardware;
import redbacks.robot.archetype.armbased.subsystems.intake.IntakeIO;
import redbacks.robot.archetype.dualcamera.subsystems.drivetrain.CameraHardware;
import redbacks.robot.archetype.dualcamera.subsystems.drivetrain.CameraIO;
import redbacks.robot.subsystems.drivetrain.DrivetrainHardware;
import redbacks.robot.subsystems.drivetrain.DrivetrainIO;
import redbacks.robot.willow.Willow;
import redbacks.robot.willow.subsystems.arm.WillowArmHardware;
import redbacks.robot.willow.subsystems.candle.CandleHardware;
import redbacks.robot.willow.subsystems.candle.CandleIO;

public class WillowHardware extends SchedulerProviderBase implements WillowIOProvider {
    private final DrivetrainHardware drivetrainHardware;
    private final CameraHardware cameraHardware;
    private final IntakeIO intakeHardware;
    private final ArmIO armHardware;
    private final PoweredClimbIO poweredClimbHardware;
    private final CandleHardware candleHardware;

    public WillowHardware(Scheduler scheduler, Willow robot) {
        super(scheduler);
        this.drivetrainHardware = new DrivetrainHardware(this, robot::getCoordinateConvention);
        this.cameraHardware = new CameraHardware(this, robot);
        this.intakeHardware = new IntakeHardware(this);
        this.armHardware = new WillowArmHardware(this);
        this.poweredClimbHardware = new PoweredClimbHardware(this);
        this.candleHardware = new CandleHardware(this);
    }

    @Override
    public DrivetrainIO getDrivetrainIO() {
        return drivetrainHardware;
    }

    @Override
    public ArmIO getArmIO() {
        return armHardware;
    }

    @Override
    public CameraIO getCameraIO() {
        return cameraHardware;
    }

    @Override
    public IntakeIO getIntakeIO() {
        return intakeHardware;
    }

    @Override
    public PoweredClimbIO getPoweredClimbIO() {
        return poweredClimbHardware;
    }

    @Override
    public CandleIO getCandleIO() {
        return candleHardware;
    }
}

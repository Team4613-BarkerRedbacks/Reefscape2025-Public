package redbacks.robot.willow.io;

import arachne4.lib.scheduler.Scheduler;
import arachne4.lib.scheduler.SchedulerProviderBase;
import redbacks.robot.archetype.armbased.subsystems.arm.ArmIO;
import redbacks.robot.archetype.armbased.subsystems.arm.ArmSim;
import redbacks.robot.archetype.armbased.subsystems.arm.PoweredClimbIO;
import redbacks.robot.archetype.armbased.subsystems.intake.IntakeSim;
import redbacks.robot.archetype.dualcamera.subsystems.drivetrain.CameraIO;
import redbacks.robot.archetype.dualcamera.subsystems.drivetrain.CameraSim;
import redbacks.robot.sim.FieldSim;
import redbacks.robot.subsystems.drivetrain.DrivetrainIO;
import redbacks.robot.subsystems.drivetrain.DrivetrainSim;
import redbacks.robot.willow.Willow;
import redbacks.robot.willow.subsystems.candle.CandleIO;

public class WillowSim extends SchedulerProviderBase implements WillowIOProvider {
    private final DrivetrainIO drivetrain;
    private final CameraIO camera;
    private final IntakeSim intake;
    private final ArmIO arm;
    private final PoweredClimbIO poweredClimbIO;
    private final CandleIO candleIO;

    public WillowSim(Scheduler scheduler, Willow robot) {
        super(scheduler);

        this.drivetrain = new DrivetrainSim.WithFullSimulation(scheduler, robot::getCoordinateConvention);
        this.camera = new CameraSim(scheduler, drivetrain);
        this.intake = new IntakeSim(scheduler);
        this.arm = new ArmSim(scheduler);
        this.poweredClimbIO = new PoweredClimbIO.Empty(scheduler);
        this.candleIO = new CandleIO.Empty(scheduler);

        new FieldSim(scheduler, robot);
    }

    @Override
    public DrivetrainIO getDrivetrainIO() {
        return drivetrain;
    }

    @Override
    public ArmIO getArmIO() {
        return arm;
    }

    @Override
    public CameraIO getCameraIO() {
        return camera;
    }

    @Override
    public IntakeSim getIntakeIO() {
        return intake;
    }

    @Override
    public PoweredClimbIO getPoweredClimbIO() {
        return poweredClimbIO;
    }

    @Override
    public CandleIO getCandleIO() {
        return candleIO;
    }
}

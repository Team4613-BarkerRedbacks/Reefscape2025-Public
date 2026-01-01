package redbacks.robot.willow;

import arachne4.lib.ArachneRobotWithAdvantageKit.Mode;
import arachne4.lib.AutoManager;
import arachne4.lib.game.GameState;
import arachne4.lib.scheduler.Scheduler;
import arachne4.lib.scheduler.SchedulerProvider;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.measure.Distance;
import redbacks.robot.Objective;
import redbacks.robot.archetype.armbased.ArmBasedRobot;
import redbacks.robot.archetype.armbased.subsystems.arm.Arm;
import redbacks.robot.archetype.armbased.subsystems.intake.AlgaeShooter;
import redbacks.robot.archetype.armbased.subsystems.intake.CoralIntake;
import redbacks.robot.archetype.dualcamera.subsystems.drivetrain.DualCameraDrivetrain;
import redbacks.robot.willow.io.WillowHardware;
import redbacks.robot.willow.io.WillowIOProvider;
import redbacks.robot.willow.io.WillowSim;
import redbacks.robot.willow.subsystems.candle.Candle;
import redbacks.robot.willow.subsystems.drivetrain.WillowDrivetrain;

public class Willow extends ArmBasedRobot {
    @SuppressWarnings("unused")
    private final WillowMappings mappings = new WillowMappings(this);

    final DualCameraDrivetrain drivetrain;
    final CoralIntake intake;
    final Arm arm;
    final AlgaeShooter shooter;
    final Candle candle;

    public Willow(SchedulerProvider schedulerProvider, Mode mode) {
        super(schedulerProvider);

        WillowIOProvider io = switch (mode) {
            case REAL -> new WillowHardware(scheduler, this);
            case SIMULATED -> new WillowSim(scheduler, this);
            default -> new WillowIOProvider.Empty(scheduler, this);
        };

        this.drivetrain = new WillowDrivetrain(this, io);
        this.intake = new CoralIntake(this, io);
        this.arm = new Arm(this, io);
        this.shooter = new AlgaeShooter(this, io);
        this.candle = new Candle(this, io);

        AutoManager<Willow, Auto> autos = new AutoManager<>(this, Auto.DO_NOTHING, Auto.values());
        registerHandler(Scheduler.EXECUTE, autos);
        registerHandler(Scheduler.GAME_STATE_CHANGE, to(GameState.AUTO), autos::startAuto);
        registerHandler(Scheduler.GAME_STATE_CHANGE, from(GameState.AUTO), autos::stopAuto);
    }

    @Override
    public Pose2d getPosition() {
        return drivetrain.getPosition();
    }

    @Override
    public ChassisSpeeds getFieldRelativeVelocity() {
        return drivetrain.getFieldRelativeVelocity();
    }

    @Override
    public Objective getObjective() {
        return arm.getObjective();
    }

    @Override
    public Distance getDistanceToTarget() {
        return drivetrain.getDistanceToTarget();
    }

    @Override
    public boolean hasGamePiece() {
        return intake.hasCoral();
    }

    @Override
    public boolean armIsAtTarget() {
        return arm.armIsAtTarget();
    }

    @Override
    public boolean isClimberEngaged() {
        return arm.isClimberEngaged();
    }

    @Override
    public boolean isWithinArmInterpolationRange() {
        return arm.isWithinInterpolationRange();
    }
}

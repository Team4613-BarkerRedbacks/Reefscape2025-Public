package redbacks.robot.archetype.armbased.subsystems.intake;

import arachne4.lib.Constants;
import arachne4.lib.behaviours.Behaviour;
import arachne4.lib.behaviours.BehaviourManager;
import arachne4.lib.game.GameState;
import arachne4.lib.scheduler.Scheduler;
import arachne4.lib.subsystems.Subsystem;
import redbacks.robot.Objective;
import redbacks.robot.Objective.ObjectiveType;
import redbacks.robot.Robot2025;
import redbacks.robot.archetype.armbased.ArmBasedIOProvider;
import redbacks.robot.archetype.armbased.ArmBasedMappings;

public class AlgaeShooter extends Subsystem {
    private final AlgaeShooterConstants CONSTANTS = Constants.get(AlgaeShooterConstants.class);
    private final AlgaeShooterMappings mappings = scheduler.getMappings(AlgaeShooterMappings.class);
    private final ArmBasedMappings robotMappings = scheduler.getMappings(ArmBasedMappings.class);

    private final IntakeIO io;
    private final BehaviourManager<Behaviour> behaviours;

    private final Robot2025 robot;

    private final Behaviour intake = Behaviour.thatRunsRepeatedly(() -> setPower(hasAlgae() ? 0 : CONSTANTS.intakePower()));
    private final Behaviour shoot = Behaviour.thatRunsOnce(() -> setPower(CONSTANTS.shootPower()));
    private final Behaviour outtake = Behaviour.thatRunsOnce(() -> setPower(CONSTANTS.outtakePower()));
    private final Behaviour stop = Behaviour.thatRunsOnce(() -> setPower(0));

    public AlgaeShooter(Robot2025 robot, ArmBasedIOProvider io) {
        super(robot);
        this.io = io.getIntakeIO();
        this.robot = robot;

        this.behaviours = new BehaviourManager<Behaviour>(this, stop);
        registerHandler(Scheduler.EXECUTE, behaviours);
    }

    public void intake() {
        behaviours.changeToModeIfNotAlreadyIn(intake);
    }

    public void shoot() {
        behaviours.changeToModeIfNotAlreadyIn(shoot);
    }

    public void outtake() {
        behaviours.changeToModeIfNotAlreadyIn(outtake);
    }

    public void stop() {
        behaviours.changeToModeIfNotAlreadyIn(stop);
    }

    private boolean hasAlgae() {
        return io.inputs.isObjectInIntake;
    }

    public void setPower(double speed) {
        io.setAlgaeShooterPercentageOutput(speed);
    }

    {
        registerHandler(Scheduler.EXECUTE, GameState.DRIVER_CONTROLLED_STATES, this::manageModes);
    }
    private void manageModes() {
        if (robot.getObjective() == Objective.ALGAE_SHOOT) {
            if (robotMappings.takeAction.get()) shoot();
            else stop();
        }
        else if (robot.getObjective().type == ObjectiveType.ALGAE_IN_NET) {
            if (robotMappings.takeAction.get() || mappings.outtake.get()) outtake();
            else intake();
        }
        else {
            stop();
        }
    }
}

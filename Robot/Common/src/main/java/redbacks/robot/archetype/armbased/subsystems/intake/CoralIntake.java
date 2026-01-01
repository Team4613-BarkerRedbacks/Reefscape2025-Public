package redbacks.robot.archetype.armbased.subsystems.intake;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;
import arachne4.lib.Constants;
import arachne4.lib.behaviours.Behaviour;
import arachne4.lib.behaviours.BehaviourManager;
import arachne4.lib.game.GameState;
import arachne4.lib.scheduler.Scheduler;
import arachne4.lib.subsystems.Subsystem;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import redbacks.robot.Objective;
import redbacks.robot.Objective.ObjectiveType;
import redbacks.robot.archetype.armbased.ArmBasedIOProvider;
import redbacks.robot.archetype.armbased.ArmBasedMappings;
import redbacks.robot.archetype.armbased.ArmBasedRobot;
import redbacks.robot.archetype.armbased.subsystems.arm.ArmMappings;

public class CoralIntake extends Subsystem {
    private static final CoralIntakeConstants CONSTANTS = Constants.get(CoralIntakeConstants.class);
    private final IntakeMappings mappings = scheduler.getMappings(IntakeMappings.class);
    private final ArmBasedMappings robotMappings = scheduler.getMappings(ArmBasedMappings.class);
    private final ArmMappings armMappings = scheduler.getMappings(ArmMappings.class);

    private final BehaviourManager<Behaviour> behaviours;

    private final Behaviour outtakingL1 = Behaviour.thatRunsOnce(() -> setIntakePower(CONSTANTS.outtakePowerL1()));
    private final Behaviour outtakingBall = Behaviour.thatRunsOnce(() -> setIntakePower(CONSTANTS.ballOuttakePower()));
    private final Behaviour outtakingPreload = Behaviour.thatRunsOnce(() -> setIntakePower(CONSTANTS.outtakePreloadPower()));
    private final Behaviour outtakingL2 = new OuttakingBehaviour(this::getOuttakeSpeedForL2);
    private final Behaviour outtaking = new OuttakingBehaviour(CONSTANTS::outtakePower);

    private final Behaviour stopRunning = Behaviour.thatRunsOnce(() -> setIntakePower(0));
    private final Behaviour unJam = Behaviour.thatRunsOnce(() -> setIntakePower(CONSTANTS.unjamPower()));
    private final Behaviour intaking = Behaviour.thatRunsRepeatedly(() -> setIntakePower(hasCoral() ? 0 : CONSTANTS.intakePower()));
    private final Behaviour intakeFromFloor = Behaviour.thatRunsRepeatedly(
        () -> setIntakePower(hasCoral() ? 0 : CONSTANTS.floorIntakePower()));

    private final Behaviour intakingBall = new Behaviour() {
        boolean hasAlgae;
        List<Double> readings;

        @Override
        public void onEnterMode() {
            hasAlgae = false;
            readings = new ArrayList<>();
        }

        @Override
        public void run() {
            if (armMappings.getAlgaeForProcessor.get()) {
                setIntakePower(CONSTANTS.intakeBallPower());
            }
            else if (!hasAlgae) {
                setIntakePower(CONSTANTS.intakeBallPower());
                readings.add(io.inputs.coralIntakeStatorCurrent.in(Units.Amps));
                if (readings.size() > 20) {
                    readings.remove(0);
                }
                double total = 0;
                for (double reading : readings) {
                    total += reading;
                }
                SmartDashboard.putNumber("average current ball", total / 20);
                if (total / 20 > CONSTANTS.holdingAlgaeCurrentThreshold()) {
                    hasAlgae = true;
                    System.out.println("algae detected");
                }
            }
            else {
                setIntakePower(0);
            }
        }
    };

    private class OuttakingBehaviour implements Behaviour {
        double ejectingStartTime;
        double unjamStartTime;
        boolean isUnjamming;

        final DoubleSupplier outtakeSpeedSupplier;

        OuttakingBehaviour(DoubleSupplier outtakeSpeedSupplier) {
            super();
            this.outtakeSpeedSupplier = outtakeSpeedSupplier;
        }

        @Override
        public void onEnterMode() {
            setIntakePower(outtakeSpeedSupplier.getAsDouble());
            ejectingStartTime = Timer.getFPGATimestamp();
            isUnjamming = false;
        }

        @Override
        public void run() {
            if (Timer.getFPGATimestamp() - ejectingStartTime >= CONSTANTS.timeUntilJammedSeconds() && hasCoral()) {
                if (!isUnjamming) {
                    setIntakePower(CONSTANTS.unjamPower());
                    unjamStartTime = Timer.getFPGATimestamp();
                    isUnjamming = true;
                }
            }
            else if (Timer.getFPGATimestamp() - unjamStartTime >= CONSTANTS.timeToUnjamSeconds() || !hasCoral()) {
                if (isUnjamming) {
                    setIntakePower(outtakeSpeedSupplier.getAsDouble());
                    ejectingStartTime = Timer.getFPGATimestamp();
                    isUnjamming = false;
                }
            }
            else {
                setIntakePower(outtakeSpeedSupplier.getAsDouble());
            }
        }
    }

    private final IntakeIO io;

    private final ArmBasedRobot robot;

    public CoralIntake(ArmBasedRobot robot, ArmBasedIOProvider io) {
        super(robot);
        this.io = io.getIntakeIO();
        this.robot = robot;

        this.behaviours = new BehaviourManager<Behaviour>(this.io, stopRunning);
        registerHandler(Scheduler.EXECUTE, behaviours);
    }

    public boolean hasCoral() {
        return io.inputs.isObjectInIntake;
    }

    public void intake() {
        behaviours.changeToModeIfNotAlreadyIn(intaking);
    }

    public void intakeFloor() {
        behaviours.changeToModeIfNotAlreadyIn(intakeFromFloor);
    }

    public void scoreOnBranch() {
        behaviours.changeToModeIfNotAlreadyIn(outtaking);
    }

    public void scorePreload() {
        behaviours.changeToModeIfNotAlreadyIn(outtakingPreload);
    }

    public void intakeBall() {
        behaviours.changeToModeIfNotAlreadyIn(intakingBall);
    }

    public void stop() {
        behaviours.changeToModeIfNotAlreadyIn(stopRunning);
    }

    private void setIntakePower(double power) {
        io.setCoralIntakePercentageOutput(power);
    }

    private double getOuttakeSpeedForL2() {
        return CONSTANTS.outtakePowerL2().get(robot.getDistanceToTarget());
    }

    {
        registerHandler(Scheduler.GAME_STATE_CHANGE, to(GameState.AUTO), this::disableBehaviours);
    }
    private void disableBehaviours() {
        behaviours.changeToMode(stopRunning);
    }

    {
        registerHandler(Scheduler.EXECUTE, GameState.DRIVER_CONTROLLED_STATES, this::manageModes);
    }
    private void manageModes() {
        Objective objective = robot.getObjective();

        if (mappings.unjamOverride.get()) {
            behaviours.changeToModeIfNotAlreadyIn(unJam);
        }
        else if (objective == Objective.INTAKE_HP) {
            if (robotMappings.takeAction.get()) {
                behaviours.changeToModeIfNotAlreadyIn(unJam);
            }
            else {
                intake();
            }
        }
        else if (objective == Objective.INTAKE_GROUND) {
            if (robotMappings.takeAction.get()) {
                behaviours.changeToModeIfNotAlreadyIn(unJam);
            }
            else {
                intakeFloor();
            }
        }
        else if (objective.type == ObjectiveType.ALGAE_IN_NET) {
            stop();
        }
        else if (objective == Objective.ALGAE_INTAKE_FOR_PROCESSOR) {
            if (robotMappings.takeAction.get()) {
                behaviours.changeToModeIfNotAlreadyIn(outtakingBall);
            }
            else {
                behaviours.changeToModeIfNotAlreadyIn(intakingBall);
            }
        }
        else if (objective == Objective.SCORE_L3) {
            if (robotMappings.takeAction.get()) {
                scoreOnBranch();
            }
            else {
                intake();
            }
        }
        else if (objective == Objective.SCORE_L1) {
            if (robotMappings.takeAction.get()) {
                behaviours.changeToModeIfNotAlreadyIn(outtakingL1);
            }
            else {
                stop();
            }
        }
        else if (objective == Objective.SCORE_L2) {
            if (robotMappings.takeAction.get()) {
                behaviours.changeToModeIfNotAlreadyIn(outtakingL2);
            }
            else {
                stop();
            }
        }
        else if (objective.type == ObjectiveType.CLIMB) {
            stop();
        }
        else {
            intake();
        }
    }
}

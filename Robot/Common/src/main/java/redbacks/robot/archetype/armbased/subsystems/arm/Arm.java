package redbacks.robot.archetype.armbased.subsystems.arm;

import static arachne4.lib.sequences.Actionable.DO;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedList;
import java.util.List;
import java.util.Optional;
import java.util.function.Function;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import arachne4.lib.Constants;
import arachne4.lib.behaviours.Behaviour;
import arachne4.lib.behaviours.BehaviourManager;
import arachne4.lib.color.ColorUtil;
import arachne4.lib.game.GameState;
import arachne4.lib.logging.ArachneLogger;
import arachne4.lib.scheduler.Scheduler;
import arachne4.lib.sequences.Actionable;
import arachne4.lib.subsystems.Subsystem.SubsystemWithRobotReference;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import redbacks.field.FieldLocations;
import redbacks.field.GameConstants;
import redbacks.lib.math.characteristics.MotionConstraints.AngularMotionConstraints;
import redbacks.robot.Objective;
import redbacks.robot.Objective.ObjectiveType;
import redbacks.robot.archetype.armbased.ArmBasedIOProvider;
import redbacks.robot.archetype.armbased.ArmBasedMappings;
import redbacks.robot.archetype.armbased.ArmBasedRobot;
import redbacks.robot.archetype.dualcamera.subsystems.drivetrain.DualCameraDrivetrainMappings;

public class Arm extends SubsystemWithRobotReference<ArmBasedRobot> {
    private static final ArmConstants CONSTANTS = Constants.get(ArmConstants.class);

    private final ArmMappings mappings = scheduler.getMappings(ArmMappings.class);
    private final ArmBasedMappings robotMappings = scheduler.getMappings(ArmBasedMappings.class);
    private final DualCameraDrivetrainMappings driveMappings = scheduler.getMappings(DualCameraDrivetrainMappings.class);

    protected final ArmIO io;
    protected final PoweredClimbIO poweredClimbIO;

    private final ArmVisualiser visualiserCurrentPos, visualiserTargetPos;
    private final ArrayList<ArmVisualiser> waypointVisualisers = new ArrayList<>();

    protected final BehaviourManager<ArmBehaviour> movementBehaviours;

    private ArmAngles manualOffsets = new ArmAngles(Units.Degrees.zero(), Units.Degrees.zero());
    private ArmAngles immediateTarget;

    private AngularMotionConstraints currentLowerArmConstraints = CONSTANTS.motionConstraintsForPositiveMotion().lowerArm;
    private AngularMotionConstraints currentUpperArmConstraints = CONSTANTS.motionConstraintsForPositiveMotion().upperArm;

    private double lastSawCoralTime, lastDidNotSeeCoralTime;

    private boolean shouldEnableRelativeArmLimits = true;

    public Arm(ArmBasedRobot robot, ArmBasedIOProvider io) {
        super(robot);
        this.io = io.getArmIO();
        this.poweredClimbIO = io.getPoweredClimbIO();

        this.visualiserCurrentPos = new ArmVisualiser(
            "Actual",
            new ArmAngles(this.io.inputs.lowJoint, this.io.inputs.highJoint),
            Color.kDarkRed);

        this.visualiserTargetPos = new ArmVisualiser(
            "Target",
            new ArmAngles(this.io.inputs.lowJoint, this.io.inputs.highJoint),
            Color.kGreen);

        this.movementBehaviours = new BehaviourManager<>(robot, goToIntakeFromHp);
        registerHandler(Scheduler.EXECUTE, movementBehaviours);

        // ----- Automatic triggers -----

        registerHandler(Scheduler.EXECUTE, GameState.DRIVER_CONTROLLED_STATES, () -> {
            Objective robotObjective = robot.getObjective();
            double currentTime = Timer.getFPGATimestamp();
            double thresholdBeforeMove = CONSTANTS.detectionDurationBeforeAutoMoveSeconds();

            if (robotObjective.type == ObjectiveType.CORAL) {
                if (robot.hasGamePiece()) lastSawCoralTime = currentTime;
                else lastDidNotSeeCoralTime = currentTime;

                if ((robotObjective == Objective.INTAKE_HP || robotObjective == Objective.INTAKE_GROUND)
                    && currentTime - lastDidNotSeeCoralTime > thresholdBeforeMove) {
                    // If we have coral, and are intake mode, go to L2
                    goToLevel2();
                }
                else if ((robotObjective == Objective.SCORE_L2 || robotObjective == Objective.SCORE_L3)
                    && currentTime - lastSawCoralTime > thresholdBeforeMove) {
                        // Go to intake from HP if we were in a scoring mode but no longer have coral
                        goToIntakeFromHp();
                    }
            }
            else if (robotObjective.type == ObjectiveType.ALGAE_IN_NET) {
                if (robot.hasGamePiece()) lastSawCoralTime = currentTime;
                else lastDidNotSeeCoralTime = currentTime;

                if (robotObjective != Objective.ALGAE_SHOOT && currentTime - lastDidNotSeeCoralTime > thresholdBeforeMove) {
                    goToScoreAlgaeInBarge();
                }
                else if (robotObjective == Objective.ALGAE_SHOOT
                    && currentTime - lastSawCoralTime > (robotObjective == Objective.ALGAE_FROM_GROUND ? 0.2 : thresholdBeforeMove)) {
                        goToDynamicallyDescoreAlgae();
                    }
            }
            else if (getObjective() == Objective.PRE_CLIMB) {
                if (poweredClimbIO.inputs.isClimberEngaged) climb();
            }
        });

        // ----- Movement mappings -----

        registerHandler(mappings.goToLevel1.onPress(), this::goToLevel1);
        registerHandler(mappings.goToLevel2.onPress(), this::goToLevel2);
        registerHandler(mappings.goToLevel3.onPress(), this::goToLevel3Teleop);

        registerHandler(mappings.coralIntake.onChange(), usingToBoolean(isPressed -> {
            if (isPressed) goToIntakeFromFloor();
            else goToIntakeFromHp();
        }));

        registerHandler(mappings.getAlgaeFromReef.onPress(), this::goToDynamicallyDescoreAlgae);
        registerHandler(mappings.getAlgaeFromReefLevel2Only.onPress(), this::goToDescoreAlgaeFromL2);
        registerHandler(mappings.getAlgaeFromReefLevel3Only.onPress(), this::goToDescoreAlgaeFromL3);
        registerHandler(mappings.goToShootAlgae.onPress(), this::goToScoreAlgaeInBarge);

        registerHandler(mappings.getAlgaeFromGround.onPress(), this::goToPickupAlgaeFromGround);
        registerHandler(mappings.getAlgaeFromGround.onRelease(), () -> {
            if (getObjective() == Objective.ALGAE_FROM_GROUND) {
                if (robot.hasGamePiece()) this.goToScoreAlgaeInBarge();
                else this.goToIntakeFromHp();
            }
        });
        registerHandler(mappings.getAlgaeForProcessor.onPress(), this::goToPickUpAlgaeForProcessor);
        registerHandler(robotMappings.takeAction.onRelease(), () -> {
            if (getObjective() == Objective.ALGAE_INTAKE_FOR_PROCESSOR) this.goToPickUpAlgaeForProcessor();
        });
        registerHandler(mappings.unbeach.onPress(), this::unbeach);
        registerHandler(robotMappings.takeAction.onPress(), () -> {
            if (getObjective() == Objective.ALGAE_INTAKE_FOR_PROCESSOR) releaseAlgae();
        });

        registerHandler(mappings.preClimb.onPress(), this::goToPreClimb);
        registerHandler(robotMappings.takeAction.onPress(), () -> {
            if (getObjective() == Objective.PRE_CLIMB) climb();
        });

        // ----- Manual controls -----

        registerHandler(mappings.resetOffEncoders.onPress(), () -> {
            resetOffEncoders();
            resetManualOffset();
        });

        registerHandler(mappings.manualUpperArmUp.onPress(), this::raiseUpperArmManualOffset);
        registerHandler(mappings.manualUpperArmDown.onPress(), this::lowerUpperArmManualOffset);

        registerHandler(mappings.manualLowerArmUp.onPress(), this::raiseLowerArmManualOffset);
        registerHandler(mappings.manualLowerArmDown.onPress(), this::lowerLowerArmManualOffset);

        // ----- Automation -----

        registerHandler(Scheduler.EXECUTE, this::updateMotorTargetsSafely);
    }

    // -----------------------------------------
    // Movement behaviours
    // -----------------------------------------

    // ----- Score coral -----

    public void goToLevel1() {
        movementBehaviours.changeToModeIfNotAlreadyIn(goToScoreCoralL1);
    }
    private final ArmBehaviour goToScoreCoralL1 = new SimpleMoveBehaviour(Objective.SCORE_L1, CONSTANTS.coralLevel1Position());

    public void goToLevel2() {
        movementBehaviours.changeToModeIfNotAlreadyIn(goToDynamicallyScoreCoralL2);
    }

    public void goToPreAlign() {
        movementBehaviours.changeToModeIfNotAlreadyIn(goToPreAlign);
    }
    private final ArmBehaviour goToPreAlign = new SimpleMoveBehaviour(Objective.SCORE_L2, CONSTANTS.coralPreAlignPosition());

    public void goToLevel3Teleop() {
        movementBehaviours.changeToMode(goToDynamicallyScoreCoralL3);
    }

    private final ArmBehaviour goToDynamicallyScoreCoralL2 = new DynamicMoveBehaviour(
        Objective.SCORE_L2,
        () -> CONSTANTS.l2DynamicPositions().get(robot.getDistanceToTarget().plus(GameConstants.CORAL_COMPENSATION_OFFSET))) {
        private boolean interpolate;

        @Override
        public void onEnterMode() {
            super.onEnterMode();
            interpolate = false;
        }

        @Override
        public void run() {
            if (driveMappings.snapToReefLeft.get() || driveMappings.snapToReefRight.get()) {
                interpolate = true;
            }

            if (interpolate) super.run();
            else setTargetPosition(CONSTANTS.intakeFromHumanPlayerPosition(), Optional.empty());
        }
    };

    private final ArmBehaviour goToDynamicallyScoreCoralL3 = new DynamicMoveBehaviour(
        Objective.SCORE_L3,
        () -> CONSTANTS.l3DynamicPositions().get(robot.getDistanceToTarget().plus(GameConstants.CORAL_COMPENSATION_OFFSET))) {
        private boolean interpolate;

        @Override
        public void onEnterMode() {
            super.onEnterMode();
            interpolate = false;
        }

        @Override
        public void run() {
            if (driveMappings.snapToReefLeft.get() || driveMappings.snapToReefRight.get()) {
                interpolate = true;
            }

            if (interpolate) super.run();
            else setTargetPosition(CONSTANTS.intakeFromHumanPlayerPosition(), Optional.empty());
        }
    };

    // ----- Intake coral -----
    double encoderDifferenceDegrees = 0;

    public void goToIntakeFromHp() {
        movementBehaviours.changeToModeIfNotAlreadyIn(goToIntakeFromHp);
    }
    private final ArmBehaviour goToIntakeFromHp = new SimpleMoveBehaviour(Objective.INTAKE_HP, CONSTANTS.intakeFromHumanPlayerPosition());

    public void goToIntakeFromFloor() {
        movementBehaviours.changeToModeIfNotAlreadyIn(goToIntakeFromFloor);
    }
    private final ArmBehaviour goToIntakeFromFloor = new DynamicMoveBehaviour(
        Objective.INTAKE_GROUND,
        this::getGroundTargetFromEncoders,
        CONSTANTS.motionConstraintsForGround());

    private ArmAngles getGroundTargetFromEncoders() {
        final double maximumAbsoluteOffsetDegrees = 10;

        if (Math.abs(io.inputs.highJointVelocity.in(Units.DegreesPerSecond)) <= CONSTANTS.maximumVelocityForGroundOffsetDegreesPerSec()) {
            encoderDifferenceDegrees = MathUtil.clamp(
                io.inputs.highJoint.minus(io.inputs.encoderHighJoint).in(Units.Degrees),
                -maximumAbsoluteOffsetDegrees,
                maximumAbsoluteOffsetDegrees);
        }

        return new ArmAngles(
            CONSTANTS.intakeCoralFromGroundPosition().lowerPivot,
            CONSTANTS.intakeCoralFromGroundPosition().upperPivot.plus(Units.Degrees.of(encoderDifferenceDegrees)));
    }
    // ----- Algae for net -----

    public void goToDescoreAlgaeFromL2() {
        movementBehaviours.changeToModeIfNotAlreadyIn(goToDescoreAlgaeFromL2);
    }
    private final ArmBehaviour goToDescoreAlgaeFromL2 = new SimpleMoveBehaviour(
        Objective.ALGAE_FROM_REEF,
        CONSTANTS.descoreAlgaeL2Position());

    public void goToDescoreAlgaeFromL3() {
        movementBehaviours.changeToModeIfNotAlreadyIn(goToDescoreAlgaeFromL3);
    }
    private final ArmBehaviour goToDescoreAlgaeFromL3 = new SimpleMoveBehaviour(
        Objective.ALGAE_FROM_REEF,
        CONSTANTS.descoreAlgaeL3Position());

    public void goToDynamicallyDescoreAlgae() {
        movementBehaviours.changeToModeIfNotAlreadyIn(goToDynamicallyDescoreAlgae);
    }
    private final ArmBehaviour goToDynamicallyDescoreAlgae = new DynamicMoveBehaviour(
        Objective.ALGAE_FROM_REEF,
        () -> chooseAlgaeTarget());

    public void goToScoreAlgaeInBargeBackwards() {
        movementBehaviours.changeToModeIfNotAlreadyIn(goToScoreAlgaeInBargeBackwards);
    }
    private final ArmBehaviour goToScoreAlgaeInBargeBackwards = new SimpleMoveBehaviour(
        Objective.ALGAE_SHOOT,
        new ArmAngles(Units.Degrees.of(100), Units.Degrees.of(95)));

    public void goToDescoreAlgaeFromLollipop() {
        movementBehaviours.changeToModeIfNotAlreadyIn(goToDescoreAlgaeFromLollipop);
    }
    private final ArmBehaviour goToDescoreAlgaeFromLollipop = new SimpleMoveBehaviour(
        Objective.ALGAE_FROM_REEF,
        CONSTANTS.lollipopPosition());

    public void goToScoreAlgaeInBarge() {
        movementBehaviours.changeToModeIfNotAlreadyIn(goToScoreAlgaeInBarge);
    }
    private final MoveArmAutomaticallyFromReefToBarge goToScoreAlgaeInBarge = new MoveArmAutomaticallyFromReefToBarge();

    public void goToPickupAlgaeFromGround() {
        movementBehaviours.changeToModeIfNotAlreadyIn(goToPickupAlgaeFromGround);
    }
    private final WaypointMoveBehaviour goToPickupAlgaeFromGround = new WaypointMoveBehaviour(
        Objective.ALGAE_FROM_GROUND,
        Arrays.asList(CONSTANTS.algaeFromGroundWaypoint(), CONSTANTS.algaeFromGround())) {
        @Override
        public void run() {
            super.run();

            if (waypointQueue.isEmpty()) {
                shouldEnableRelativeArmLimits = false;
            }
        }

        @Override
        public void onLeaveMode() {
            shouldEnableRelativeArmLimits = true;
        }

        @Override
        boolean shouldMoveToNextWaypoint() {
            return Math.abs((io.inputs.highJoint.minus(immediateTarget.upperPivot)).in(Units.Degrees)) < 5;
        };
    };

    // ----- Algae for processor -----

    public void goToPickUpAlgaeForProcessor() {
        movementBehaviours.changeToModeIfNotAlreadyIn(goToPickUpAlgaeForProcessor);
    }
    private final ArmBehaviour goToPickUpAlgaeForProcessor = new SimpleMoveBehaviour(
        Objective.ALGAE_INTAKE_FOR_PROCESSOR,
        CONSTANTS.holdAlgaePosition());

    public void unbeach() {
        movementBehaviours.changeToModeIfNotAlreadyIn(unbeach);
    }
    private final ArmBehaviour unbeach = new SimpleMoveBehaviour(Objective.ALGAE_INTAKE_FOR_PROCESSOR, CONSTANTS.unBeachPosition());

    public void releaseAlgae() {
        movementBehaviours.changeToModeIfNotAlreadyIn(releaseAlgae);
    }
    private final ArmBehaviour releaseAlgae = new SimpleMoveBehaviour(
        Objective.ALGAE_INTAKE_FOR_PROCESSOR,
        CONSTANTS.releaseAlgaePosition());

    // ----- Climb -----

    public void goToPreClimb() {
        movementBehaviours.changeToModeIfNotAlreadyIn(goToPreClimb);
    }
    private final ArmBehaviour goToPreClimb = new SimpleMoveBehaviour(Objective.PRE_CLIMB, CONSTANTS.preClimbPosition()) {
        @Override
        public void onEnterMode() {
            super.onEnterMode();
            poweredClimbIO.setClimbPower(CONSTANTS.climbWheelPower());
        }

        @Override
        public void onLeaveMode() {
            super.onLeaveMode();
            poweredClimbIO.setClimbPower(0);
        }
    };

    public void climb() {
        movementBehaviours.changeToModeIfNotAlreadyIn(climb);
    }
    private final ArmBehaviour climb = new SimpleMoveBehaviour(
        Objective.CLIMB,
        CONSTANTS.climbPosition(),
        CONSTANTS.motionConstraintsForClimb());

    // ----- Free-form autonomous positions -----

    public Actionable doSetTarget(Objective objective, ArmAngles target, Optional<ArmMotionConstraints> motionConstraints) {
        return DO(() -> movementBehaviours.changeToMode(new SimpleMoveBehaviour(objective, target, motionConstraints.orElse(null))));
    }

    public Actionable doDynamicTarget(
            Objective objective,
            Supplier<ArmAngles> targetSupplier,
            Optional<ArmMotionConstraints> motionConstraints) {
        return DO(
            () -> movementBehaviours.changeToMode(new DynamicMoveBehaviour(objective, targetSupplier, motionConstraints.orElse(null))));
    }

    // -----------------------------------------
    // Manual controls
    // -----------------------------------------

    private void resetManualOffset() {
        setManualOffset(manualOffsets -> new ArmAngles(Units.Degrees.zero(), Units.Degrees.zero()));
    }

    private void raiseUpperArmManualOffset() {
        setManualOffset(
            manualOffsets -> manualOffsets.plus(
                new ArmAngles(
                    Units.Degrees.zero(),
                    Units.Degrees.of(1))));
    }

    private void lowerUpperArmManualOffset() {
        setManualOffset(
            manualOffsets -> manualOffsets.plus(
                new ArmAngles(
                    Units.Degrees.zero(),
                    Units.Degrees.of(-1))));
    }

    private void raiseLowerArmManualOffset() {
        setManualOffset(
            manualOffsets -> manualOffsets.plus(
                new ArmAngles(
                    Units.Degrees.of(-1), // Minus to send away from 180
                    Units.Degrees.zero())));
    }

    private void lowerLowerArmManualOffset() {
        setManualOffset(
            manualOffsets -> manualOffsets.plus(
                new ArmAngles(
                    Units.Degrees.of(1), // Plus to send towards 180
                    Units.Degrees.zero())));
    }

    private void setManualOffset(Function<ArmAngles, ArmAngles> fromPreviousOffset) {
        ArmAngles targetWithoutOffset = immediateTarget.minus(manualOffsets);
        manualOffsets = fromPreviousOffset.apply(manualOffsets);

        setTargetPosition(
            targetWithoutOffset,
            Optional.of(new ArmMotionConstraints(currentLowerArmConstraints, currentUpperArmConstraints)));
    }

    // -----------------------------------------
    // Public accessors
    // -----------------------------------------

    public Objective getObjective() {
        return movementBehaviours.getCurrentMode().objective;
    }

    public ArmAngles getAngles() {
        return new ArmAngles(io.inputs.lowJoint, io.inputs.highJoint);
    }

    public boolean armIsAtTarget() {
        return movementBehaviours.getCurrentMode().isInPositionForOuttake();
    }

    public boolean isClimberEngaged() {
        return poweredClimbIO.inputs.isClimberEngaged;
    }

    public boolean isWithinInterpolationRange() {
        return Math.abs(robot.getDistanceToTarget().in(Units.Meters)) <= CONSTANTS.maxInterpolationDistance().in(Units.Meters);
    }

    public ArmAngles getPosition() {
        return new ArmAngles(io.inputs.lowJoint, io.inputs.highJoint);
    }

    public void resetOffEncoders() {
        io.resetOffEncoders();
    }

    // -----------------------------------------
    // Internal operations
    // -----------------------------------------

    private void setTargetPosition(ArmAngles targetAngles) {
        setTargetPosition(targetAngles, Optional.empty());
    }

    private void setTargetPosition(ArmAngles targetAngles, Optional<ArmMotionConstraints> motionConstraintsOverride) {
        ArmAngles constrainedTargetAngles = new ArmAngles(
            Units.Radians.of(
                MathUtil.clamp(
                    targetAngles.lowerPivot.in(Units.Radians),
                    CONSTANTS.minimumAngleLow().in(Units.Radians),
                    CONSTANTS.maximumAngleLow().in(Units.Radians))),
            Units.Radians.of(
                MathUtil.clamp(
                    targetAngles.upperPivot.in(Units.Radians),
                    CONSTANTS.minimumAngleHigh().in(Units.Radians),
                    CONSTANTS.maximumAngleHigh().in(Units.Radians))));

        if (!constrainedTargetAngles.lowerPivot.isEquivalent(targetAngles.lowerPivot)
            || !constrainedTargetAngles.upperPivot.isEquivalent(targetAngles.upperPivot)) {
            ArachneLogger.getInstance()
                .warn(
                    String.format(
                        "Invalid Arm Target Position: %s, %s",
                        targetAngles.lowerPivot.in(Units.Degrees),
                        targetAngles.upperPivot.in(Units.Degrees)));
        }

        constrainedTargetAngles = constrainedTargetAngles.plus(manualOffsets);

        if (motionConstraintsOverride.isPresent()) setAllConstraints(motionConstraintsOverride.get());

        this.immediateTarget = constrainedTargetAngles;
    }

    /**
     * This function is registered to run on execute in the constructor after movement behaviours are run
     */
    private void updateMotorTargetsSafely() {
        ArmAngles targetAngles = immediateTarget;
        double lowerTarget = targetAngles.lowerPivot.baseUnitMagnitude();
        double upperTarget = targetAngles.upperPivot.baseUnitMagnitude();

        if (shouldEnableRelativeArmLimits) {
            final double lowerCurrent = io.inputs.lowJoint.baseUnitMagnitude();
            final double upperCurrent = io.inputs.highJoint.baseUnitMagnitude();

            final double upperOffsetFromLowerMin = CONSTANTS.minimumUpperAngleFromLower().baseUnitMagnitude();
            final double upperOffsetFromLowerMax = CONSTANTS.maximumUpperAngleFromLower().baseUnitMagnitude();

            lowerTarget = MathUtil.clamp(lowerTarget, upperCurrent - upperOffsetFromLowerMax, upperCurrent - upperOffsetFromLowerMin);
            upperTarget = MathUtil.clamp(upperTarget, lowerCurrent + upperOffsetFromLowerMin, lowerCurrent + upperOffsetFromLowerMax);
        }

        io.setHighAngleTarget(Units.Radians.ofBaseUnits(upperTarget));
        io.setLowAngleTarget(Units.Radians.ofBaseUnits(lowerTarget));
    }

    private boolean isAtTarget(ArmAngles unoffsetTarget) {
        double upperTargetRadians = unoffsetTarget.upperPivot.in(Units.Radians) + manualOffsets.upperPivot.in(Units.Radians);
        double lowerTargetRadians = unoffsetTarget.lowerPivot.in(Units.Radians) + manualOffsets.lowerPivot.in(Units.Radians);

        return Math.abs(io.inputs.highJoint.in(Units.Radians) - upperTargetRadians) < CONSTANTS.toleranceHigh().in(Units.Radians)
            && Math.abs(io.inputs.lowJoint.in(Units.Radians) - lowerTargetRadians) < CONSTANTS.toleranceLow().in(Units.Radians);
    }

    // ----- Modify speeds -----

    private void setAllConstraints(ArmMotionConstraints constraints) {
        setAllConstraints(constraints.lowerArm, constraints.upperArm);
    }

    private void setAllConstraints(AngularMotionConstraints lowerArmConstraints, AngularMotionConstraints upperArmConstraints) {
        setLowerArmConstraints(lowerArmConstraints);
        setUpperArmConstraints(upperArmConstraints);
    }

    private void setLowerArmConstraints(AngularMotionConstraints constraints) {
        if (constraints != currentLowerArmConstraints) io.configLowMotionMagic(currentLowerArmConstraints = constraints);
    }

    private void setUpperArmConstraints(AngularMotionConstraints constraints) {
        if (constraints != currentUpperArmConstraints) io.configHighMotionMagic(currentUpperArmConstraints = constraints);
    }

    // ----- Cartesian form <-> Double-angle form conversions -----

    private ArmAngles chooseAlgaeTarget() {
        return FieldLocations.REEF.isAlgaeL3(FieldLocations.REEF.getClosestAlgaeToPoint(robot.getTranslation()))
            ? CONSTANTS.descoreAlgaeL3Position()
            : CONSTANTS.descoreAlgaeL2Position();
    }

    // -----------------------------------------
    // Data classes
    // -----------------------------------------

    public record ArmAngles(Angle lowerPivot, Angle upperPivot) {
        public ArmAngles plus(ArmAngles other) {
            return new ArmAngles(this.lowerPivot.plus(other.lowerPivot), this.upperPivot.plus(other.upperPivot));
        }

        public ArmAngles minus(ArmAngles other) {
            return new ArmAngles(this.lowerPivot.minus(other.lowerPivot), this.upperPivot.minus(other.upperPivot));
        }
    }

    public record ArmVelocities(AngularVelocity lowerPivot, AngularVelocity upperPivot) {}

    public record ArmAccelerations(AngularAcceleration lowerPivot, AngularAcceleration upperPivot) {}

    public record ArmMotionConstraints(AngularMotionConstraints lowerArm, AngularMotionConstraints upperArm) {}

    // -----------------------------------------
    // Behaviour classes
    // -----------------------------------------

    private abstract class ArmBehaviour implements Behaviour {
        private final Objective objective;

        public ArmBehaviour(Objective objective) {
            this.objective = objective;
        }

        abstract boolean isInPositionForOuttake();
    }

    private class SimpleMoveBehaviour extends ArmBehaviour {
        private final ArmAngles target;
        private final Optional<ArmMotionConstraints> overriddenConstraints;

        public SimpleMoveBehaviour(Objective objective, ArmAngles target, ArmMotionConstraints overriddenMotionConstraints) {
            super(objective);

            this.target = target;
            this.overriddenConstraints = Optional.ofNullable(overriddenMotionConstraints);
        }

        public SimpleMoveBehaviour(Objective objective, ArmAngles target) {
            this(objective, target, null);
        }

        @Override
        public void onEnterMode() {
            setTargetPosition(target, overriddenConstraints);
        }

        @Override
        boolean isInPositionForOuttake() {
            return isAtTarget(target);
        }
    }

    private class WaypointMoveBehaviour extends ArmBehaviour {
        private final Supplier<List<ArmAngles>> waypointSupplier;
        private final Optional<ArmMotionConstraints> overriddenConstraints;

        protected final LinkedList<ArmAngles> waypointQueue = new LinkedList<>();

        public WaypointMoveBehaviour(
                Objective objective,
                Supplier<List<ArmAngles>> waypointSupplier,
                ArmMotionConstraints overriddenMotionConstraints) {
            super(objective);

            this.waypointSupplier = waypointSupplier;
            this.overriddenConstraints = Optional.ofNullable(overriddenMotionConstraints);
        }

        public WaypointMoveBehaviour(Objective objective, Supplier<List<ArmAngles>> waypointSupplier) {
            this(objective, waypointSupplier, null);
        }

        public WaypointMoveBehaviour(Objective objective, List<ArmAngles> waypoints) {
            this(objective, () -> waypoints);
        }

        @Override
        public void onEnterMode() {
            waypointQueue.clear();
            queueWaypoints(waypointSupplier.get());
            moveToNextWaypoint();
        }

        @Override
        public void run() {
            if (shouldMoveToNextWaypoint()) {
                moveToNextWaypoint();
            }
        }

        void queueWaypoints(List<ArmAngles> waypoints) {
            waypointQueue.addAll(waypoints);
        }

        void moveToNextWaypoint() {
            ArmAngles nextTarget = waypointQueue.poll();
            if (nextTarget != null) setTargetPosition(nextTarget, overriddenConstraints);
        }

        boolean shouldMoveToNextWaypoint() {
            return isAtTarget(immediateTarget);
        }

        @Override
        boolean isInPositionForOuttake() {
            return waypointQueue.isEmpty() && isAtTarget(immediateTarget);
        }
    }

    private class DynamicMoveBehaviour extends ArmBehaviour {
        private final Supplier<ArmAngles> targetSupplier;
        private final Optional<ArmMotionConstraints> overriddenConstraints;

        public DynamicMoveBehaviour(
                Objective objective,
                Supplier<ArmAngles> targetSupplier,
                ArmMotionConstraints overriddenMotionConstraints) {
            super(objective);

            this.targetSupplier = targetSupplier;
            this.overriddenConstraints = Optional.ofNullable(overriddenMotionConstraints);
        }

        public DynamicMoveBehaviour(Objective objective, Supplier<ArmAngles> targetSupplier) {
            this(objective, targetSupplier, null);
        }

        @Override
        public void run() {
            setTargetPosition(targetSupplier.get(), overriddenConstraints);
        }

        @Override
        boolean isInPositionForOuttake() {
            return isAtTarget(immediateTarget);
        }
    }

    private class MoveArmAutomaticallyFromReefToBarge extends ArmBehaviour {
        private static final double MINIMUM_SAFE_DISTANCE_FROM_REEF_METERS = 1.3;
        private static final double MAXIMUM_DISTANCE_FROM_BARGE_TO_RAISE_METERS = 4.5;

        private boolean hasReachedSafeDistanceFromReef;

        public MoveArmAutomaticallyFromReefToBarge() {
            super(Objective.ALGAE_SHOOT);
        }

        @Override
        public void onEnterMode() {
            hasReachedSafeDistanceFromReef = false;
        }

        @Override
        public void run() {
            if (robot.getTranslation().getDistance(FieldLocations.REEF.getCenter())
                > MINIMUM_SAFE_DISTANCE_FROM_REEF_METERS) {
                hasReachedSafeDistanceFromReef = true;
            }

            if (hasReachedSafeDistanceFromReef) {
                if (robot.getDistanceToTarget().in(Units.Meters) < MAXIMUM_DISTANCE_FROM_BARGE_TO_RAISE_METERS) {
                    setTargetPosition(CONSTANTS.shootAlgaePosition());
                }
                else {
                    setTargetPosition(CONSTANTS.stowWithAlgae());
                }
            }
        }

        @Override
        boolean isInPositionForOuttake() {
            return isAtTarget(CONSTANTS.shootAlgaePosition());
        }
    }

    // -----------------------------------------
    // Telemetry
    // -----------------------------------------

    {
        registerHandler(Scheduler.POST_EXECUTE, this::telemetry);
    }
    private void telemetry() {
        SmartDashboard.putNumber("distanceToReef", robot.getDistanceToTarget().in(Units.Meters));
        SmartDashboard.putNumber("targetLowJoint", immediateTarget.lowerPivot.in(Units.Degrees));
        SmartDashboard.putNumber("targetHighJoint", immediateTarget.upperPivot.in(Units.Degrees));
        SmartDashboard.putNumber("currentLowJoint", io.inputs.lowJoint.in(Units.Degrees));
        SmartDashboard.putNumber("currentHighJoint", io.inputs.highJoint.in(Units.Degrees));
        SmartDashboard.putNumber("Upper Arm Offset", manualOffsets.upperPivot.in(Units.Degrees));
        SmartDashboard.putNumber("Lower Arm Offset", manualOffsets.lowerPivot.in(Units.Degrees));

        SmartDashboard.putString("Current Objective", robot.getObjective().toString());

        Logger.recordOutput("Arm/Manual Upper Offset", manualOffsets.upperPivot);
        Logger.recordOutput("Arm/Manual Lower Offset", manualOffsets.lowerPivot);

        SmartDashboard.putBoolean("Climber Engaged", poweredClimbIO.inputs.isClimberEngaged);
    }

    {
        registerHandler(Scheduler.POST_EXECUTE, this::updateVisualisers);
    }
    private void updateVisualisers() {
        ArmAngles currentAngle = new ArmAngles(io.inputs.lowJoint, io.inputs.highJoint);

        visualiserTargetPos.update(immediateTarget);
        visualiserCurrentPos.update(currentAngle);

        ArmBehaviour currentMode = movementBehaviours.getCurrentMode();
        if (currentMode instanceof WaypointMoveBehaviour) {
            WaypointMoveBehaviour waypointBehaviour = (WaypointMoveBehaviour) currentMode;

            // Add any necessary visualisers
            for (int i = waypointVisualisers.size(); i < waypointBehaviour.waypointQueue.size(); i++) {
                waypointVisualisers.add(
                    new ArmVisualiser(
                        "Waypoint " + i,
                        waypointBehaviour.waypointQueue.get(i),
                        ColorUtil.shift(Color.kGreen, 0.2f * (i + 1), 1, 1)));
            }

            // Update visualisers
            for (int i = 0; i < waypointVisualisers.size(); i++) {
                waypointVisualisers
                    .get(i)
                    .update(i < waypointBehaviour.waypointQueue.size() ? waypointBehaviour.waypointQueue.get(i) : currentAngle);
            }
        }
        else {
            waypointVisualisers.forEach(visualiser -> visualiser.update(currentAngle));
        }
    }
}

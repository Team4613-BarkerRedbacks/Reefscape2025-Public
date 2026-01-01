package redbacks.robot.subsystems.drivetrain;

import static arachne4.lib.math.geometry.FieldCoordinateSystem.DEFAULT_ORIGIN;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.function.Function;
import org.littletonrobotics.junction.Logger;
import arachne4.lib.Constants;
import arachne4.lib.behaviours.BehaviourManager;
import arachne4.lib.function.BooleanPredicate;
import arachne4.lib.game.GameState;
import arachne4.lib.scheduler.Scheduler;
import arachne4.lib.sequences.Actionable;
import arachne4.lib.sequences.Untilable;
import arachne4.lib.sequences.actions.Action;
import arachne4.lib.sequences.actions.HostAction;
import arachne4.lib.sequences.context.ActionContext;
import arachne4.lib.subsystems.Subsystem;
import edu.wpi.first.math.controller.HolonomicDriveController;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.math.trajectory.TrajectoryConfig;
import edu.wpi.first.math.trajectory.TrajectoryGenerator;
import edu.wpi.first.math.trajectory.TrajectoryGenerator.ControlVectorList;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import redbacks.field.FieldLocations;
import redbacks.lib.math.characteristics.MotionConstraints.LinearMotionConstraints;
import redbacks.lib.math.trajectories.HeadingStrategy;
import redbacks.robot.Robot2025;
import redbacks.robot.io.IOProvider;
import redbacks.robot.subsystems.drivetrain.behaviours.DrivetrainBehaviour;
import redbacks.robot.subsystems.drivetrain.behaviours.FieldRelativeDriveBehaviour;
import redbacks.robot.subsystems.drivetrain.behaviours.SnapToAngleBehaviour;

public class CommonDrivetrain extends Subsystem {
    private static final DrivetrainConstants CONSTANTS = Constants.get(DrivetrainConstants.class);
    private final CommonDrivetrainMappings mappings = scheduler.getMappings(CommonDrivetrainMappings.class);

    private final Robot2025 robot;

    protected final DrivetrainIO io;

    protected final BehaviourManager<DrivetrainBehaviour> behaviour;
    protected final DrivetrainBehaviour fieldRelativeDriveBehaviour;

    public CommonDrivetrain(Robot2025 robot, IOProvider io) {
        super(robot);

        this.robot = robot;

        this.io = io.getDrivetrainIO();

        this.fieldRelativeDriveBehaviour = new FieldRelativeDriveBehaviour(io.getDrivetrainIO());

        this.behaviour = new BehaviourManager<>(robot, fieldRelativeDriveBehaviour);
        registerHandler(Scheduler.EXECUTE, behaviour);

        registerHandler(Scheduler.INITIALIZE, () -> this.io.setCurrentPosition(new Pose2d()));
    }

    /* Handlers */

    // Change to driver control by default whenever game state changes
    {
        registerHandler(Scheduler.GAME_STATE_CHANGE, this::changeToDriverControl);
    }
    private void changeToDriverControl() {
        behaviour.changeToMode(fieldRelativeDriveBehaviour);
    }

    {
        registerHandler(Scheduler.EXECUTE, GameState.DRIVER_CONTROLLED_STATES, this::acceptDriverInputs);
    }
    private void acceptDriverInputs() {
        var inputs = mappings.driverInputs.get();

        behaviour.getCurrentMode().acceptDriverInputs(inputs.vxPercent(), inputs.vyPercent(), inputs.vThetaPercent());
    }

    {
        registerHandler(mappings.resetHeading.onPress(), this::resetHeading);
    }
    private void resetHeading() {
        io.setCurrentPosition(new Pose2d(io.inputs.position.getTranslation(), new Rotation2d(0)));
    }

    {
        registerHandler(Scheduler.EXECUTE, this::displayOdometry);
    }
    protected void displayOdometry() {
        SmartDashboard.putNumber("Robot X", io.inputs.position.getX());
        SmartDashboard.putNumber("Robot Y", io.inputs.position.getY());
        SmartDashboard.putNumber("Robot Heading", io.inputs.position.getRotation().getDegrees());
        SmartDashboard.putString("Drivetrain Behaviour", behaviour.getCurrentMode().toString());

        var velocity = io.inputs.velocityMetresAndRadiansPerSec;
        SmartDashboard.putNumber("Drivetrain Speed MPS", Math.hypot(velocity.vxMetersPerSecond, velocity.vyMetersPerSecond));

        Logger.recordOutput(
            "Drivetrain/Pose/Actual",
            FieldLocations.FIELD_COORDINATE_SYSTEM.convert(io.inputs.position, robot.getCoordinateConvention(), DEFAULT_ORIGIN));
    }

    public void snapToTargetHeading(Rotation2d targetHeading) {
        behaviour.changeToMode(new SnapToAngleBehaviour(io, targetHeading));
    }

    /* Accessors */

    public Pose2d getPosition() {
        return io.inputs.position;
    }

    public ChassisSpeeds getFieldRelativeVelocity() {
        return io.inputs.velocityMetresAndRadiansPerSec;
    }

    public void setPosition(Distance posX, Distance posY, Rotation2d heading) {
        lastHeadingForMovement = heading;
        io.setCurrentPosition(new Pose2d(posX, posY, heading));
    }

    public void setPosition(Translation2d pos, Rotation2d heading) {
        lastHeadingForMovement = heading;
        io.setCurrentPosition(new Pose2d(pos, heading));
    }

    public void setPosition(Pose2d pose) {
        lastHeadingForMovement = pose.getRotation();
        io.setCurrentPosition(pose);
    }

    public void disableSnapToGoal() {
        behaviour.changeToMode(fieldRelativeDriveBehaviour);
    }

    /* Actionables */

    public Untilable doVelocityToWithControlVectors(
            ControlVectorList controlVectors,
            Function<Translation2d, Rotation2d> targetHeadingFromLocation,
            LinearMotionConstraints motionConstraints,
            LinearVelocity endVelocity) {
        return (host, context, conditionModifier) -> new Action(host, context, conditionModifier) {
            HolonomicDriveController controller;
            Trajectory trajectory;
            double startTimeSeconds;

            Translation2d targetLocation;
            LinearVelocity endVelocityX;
            LinearVelocity endVelocityY;

            @Override
            protected void initialize() {
                ProfiledPIDController rotationController = new ProfiledPIDController(
                    CONSTANTS.getRotationalKp(),
                    CONSTANTS.getRotationalKi(),
                    CONSTANTS.getRotationalKd(),
                    CONSTANTS.getAutoRotationMotionConstraints());
                rotationController.enableContinuousInput(-Math.PI, Math.PI);

                controller = new HolonomicDriveController(
                    new PIDController(CONSTANTS.getLinearKp(), CONSTANTS.getLinearKi(), CONSTANTS.getLinearKd()),
                    new PIDController(CONSTANTS.getLinearKp(), CONSTANTS.getLinearKi(), CONSTANTS.getLinearKd()),
                    rotationController);

                var startVelocityMetresPerSec = Math.hypot(
                    io.inputs.velocityMetresAndRadiansPerSec.vxMetersPerSecond,
                    io.inputs.velocityMetresAndRadiansPerSec.vyMetersPerSecond);

                var lastVector = controlVectors.get(controlVectors.size() - 1);
                var endAngleRadians = Math.atan2(lastVector.y[1], lastVector.x[1]);

                targetLocation = new Translation2d(lastVector.x[0], lastVector.y[0]);
                endVelocityX = endVelocity.times(Math.cos(endAngleRadians));
                endVelocityY = endVelocity.times(Math.sin(endAngleRadians));

                TrajectoryConfig trajectoryConfig = createTrajectoryConfig(motionConstraints)
                    .setStartVelocity(startVelocityMetresPerSec)
                    .setEndVelocity(endVelocity);

                trajectory = TrajectoryGenerator.generateTrajectory(controlVectors, trajectoryConfig);
                startTimeSeconds = Timer.getFPGATimestamp();

                SmartDashboard.putNumberArray(
                    "Drivetrain Target",
                    new double[] {
                        lastVector.x[0],
                        lastVector.y[0]
                });
            }

            @Override
            protected void execute() {
                Pose2d currentPosition = io.inputs.position;

                io.driveWithVelocity(
                    controller.calculate(
                        currentPosition,
                        trajectory.sample(Timer.getFPGATimestamp() - startTimeSeconds),
                        targetHeadingFromLocation.apply(currentPosition.getTranslation())));
            }

            @Override
            protected void end() {
                io.driveWithVelocity(new ChassisSpeeds(endVelocityX.in(Units.MetersPerSecond), endVelocityY.in(Units.MetersPerSecond), 0));
            }

            @Override
            protected boolean isFinished() {
                Pose2d currentPosition = io.inputs.position;
                double timeElapsedSeconds = Timer.getFPGATimestamp() - startTimeSeconds;

                return targetLocation.minus(currentPosition.getTranslation()).getNorm() < CONSTANTS.getPositionToleranceMetres()
                    && Math.abs(targetHeadingFromLocation.apply(targetLocation).minus(currentPosition.getRotation()).getRadians())
                        < CONSTANTS.getRotationToleranceRadians()
                    && timeElapsedSeconds >= trajectory.getTotalTimeSeconds();
            }
        };
    }

    public DoSplineToConfig doMoveToPose(Pose2d target) {
        return doMoveTo(target.getTranslation()).withHeading(target.getRotation());
    }

    public DoSplineToConfig doMoveTo(Translation2d target) {
        return new DoSplineToConfig(target);
    }

    private Translation2d lastSplineTarget;
    private LinearVelocity lastSplineEndVelocity;
    private Rotation2d lastHeadingForMovement = Rotation2d.fromDegrees(0);

    public final class DoSplineToConfig implements Untilable {
        private final Translation2d target;
        private final HeadingStrategy headingStrategy;

        private final LinearVelocity endVelocity;
        private final LinearMotionConstraints motionConstraints;
        private final List<Translation2d> waypoints;

        private final Translation2d startPositionForPrecomputation;
        private final LinearVelocity startVelocityForPrecomputation;
        private final Trajectory precomputedTrajectory;

        private final Translation2d lastSplineTargetBeforeBuilder;
        private final LinearVelocity lastSplineEndVelocityBeforeBuilder;

        private DoSplineToConfig(Translation2d target) {
            this.target = target;
            headingStrategy = (trajectory, timeSinceStart) -> lastHeadingForMovement;
            endVelocity = Units.MetersPerSecond.zero();
            motionConstraints = new LinearMotionConstraints(CONSTANTS.getMaxLinearVelocity(), CONSTANTS.getMaxAcceleration());
            waypoints = Collections.emptyList();
            startPositionForPrecomputation = null;
            startVelocityForPrecomputation = null;
            precomputedTrajectory = null;

            this.lastSplineTargetBeforeBuilder = CommonDrivetrain.this.lastSplineTarget;
            this.lastSplineEndVelocityBeforeBuilder = CommonDrivetrain.this.lastSplineEndVelocity;
            CommonDrivetrain.this.lastSplineTarget = target;
            CommonDrivetrain.this.lastSplineEndVelocity = endVelocity;
        }

        private DoSplineToConfig(
                Translation2d target,
                HeadingStrategy headingStrategy,
                LinearVelocity endVelocity,
                LinearMotionConstraints motionConstraints,
                List<Translation2d> waypoints,
                Translation2d startPositionForPrecomputation,
                LinearVelocity startVelocityForPrecomputation,
                Translation2d lastSplineTargetBeforeBuilder,
                LinearVelocity lastSplineEndVelocityBeforeBuilder) {
            this.target = target;
            this.headingStrategy = headingStrategy;
            this.endVelocity = endVelocity;
            this.motionConstraints = motionConstraints;
            this.waypoints = waypoints;
            this.startPositionForPrecomputation = startPositionForPrecomputation;
            this.startVelocityForPrecomputation = startVelocityForPrecomputation;
            precomputedTrajectory = computeTrajectory(startPositionForPrecomputation, startVelocityForPrecomputation);

            this.lastSplineTargetBeforeBuilder = lastSplineTargetBeforeBuilder;
            this.lastSplineEndVelocityBeforeBuilder = lastSplineEndVelocityBeforeBuilder;
        }

        private Trajectory computeTrajectory(Translation2d startPosition, LinearVelocity startVelocity) {
            if (startPosition == null || startVelocity == null) return null;

            Rotation2d startDirection = (waypoints.isEmpty() ? target : waypoints.get(0)).minus(startPosition).getAngle();
            Rotation2d endDirection = target.minus(waypoints.isEmpty() ? startPosition : waypoints.get(waypoints.size() - 1)).getAngle();

            TrajectoryConfig trajectoryConfig = createTrajectoryConfig(motionConstraints)
                .setStartVelocity(startVelocity)
                .setEndVelocity(endVelocity);

            return TrajectoryGenerator.generateTrajectory(
                new Pose2d(startPosition, startDirection),
                waypoints,
                new Pose2d(target, endDirection),
                trajectoryConfig);
        }

        public DoSplineToConfig withHeading(Rotation2d targetHeading) {
            return new DoSplineToConfig(
                target,
                (trajectory, timeSinceStart) -> targetHeading,
                endVelocity,
                motionConstraints,
                waypoints,
                startPositionForPrecomputation,
                startVelocityForPrecomputation,
                lastSplineTargetBeforeBuilder,
                lastSplineEndVelocityBeforeBuilder);
        }

        public DoSplineToConfig withHeading(HeadingStrategy targetHeadingFromLocation) {
            return new DoSplineToConfig(
                target,
                targetHeadingFromLocation,
                endVelocity,
                motionConstraints,
                waypoints,
                startPositionForPrecomputation,
                startVelocityForPrecomputation,
                lastSplineTargetBeforeBuilder,
                lastSplineEndVelocityBeforeBuilder);
        }

        public DoSplineToConfig withEndVelocity(LinearVelocity endVelocity) {
            CommonDrivetrain.this.lastSplineEndVelocity = endVelocity;
            return new DoSplineToConfig(
                target,
                headingStrategy,
                endVelocity,
                motionConstraints,
                waypoints,
                startPositionForPrecomputation,
                startVelocityForPrecomputation,
                lastSplineTargetBeforeBuilder,
                lastSplineEndVelocityBeforeBuilder);
        }

        public DoSplineToConfig withMaxVelocity(LinearVelocity maxVelocity) {
            return new DoSplineToConfig(
                target,
                headingStrategy,
                endVelocity,
                new LinearMotionConstraints(maxVelocity, motionConstraints.acceleration()),
                waypoints,
                startPositionForPrecomputation,
                startVelocityForPrecomputation,
                lastSplineTargetBeforeBuilder,
                lastSplineEndVelocityBeforeBuilder);
        }

        public DoSplineToConfig withMaxAcceleration(LinearAcceleration maxAcceleration) {
            return new DoSplineToConfig(
                target,
                headingStrategy,
                endVelocity,
                new LinearMotionConstraints(motionConstraints.velocity(), maxAcceleration),
                waypoints,
                startPositionForPrecomputation,
                startVelocityForPrecomputation,
                lastSplineTargetBeforeBuilder,
                lastSplineEndVelocityBeforeBuilder);
        }

        public DoSplineToConfig withMotionConstraints(LinearMotionConstraints motionConstraints) {
            return new DoSplineToConfig(
                target,
                headingStrategy,
                endVelocity,
                motionConstraints,
                waypoints,
                startPositionForPrecomputation,
                startVelocityForPrecomputation,
                lastSplineTargetBeforeBuilder,
                lastSplineEndVelocityBeforeBuilder);
        }

        public DoSplineToConfig withWaypoints(List<Translation2d> waypoints) {
            return new DoSplineToConfig(
                target,
                headingStrategy,
                endVelocity,
                motionConstraints,
                waypoints,
                startPositionForPrecomputation,
                startVelocityForPrecomputation,
                lastSplineTargetBeforeBuilder,
                lastSplineEndVelocityBeforeBuilder);
        }

        public DoSplineToConfig withWaypoints(Translation2d... waypoints) {
            return new DoSplineToConfig(
                target,
                headingStrategy,
                endVelocity,
                motionConstraints,
                Arrays.asList(waypoints),
                startPositionForPrecomputation,
                startVelocityForPrecomputation,
                lastSplineTargetBeforeBuilder,
                lastSplineEndVelocityBeforeBuilder);
        }

        public Untilable precomputedWithStartPosition(Translation2d startPosition) {
            return precomputedWithStartPositionAndVelocity(startPosition, Units.MetersPerSecond.zero());
        }

        public Untilable precomputedWithStartPositionAndVelocity(Translation2d startPosition, LinearVelocity startVelocity) {
            return new DoSplineToConfig(
                target,
                headingStrategy,
                endVelocity,
                motionConstraints,
                waypoints,
                startPosition,
                startVelocity,
                lastSplineTargetBeforeBuilder,
                lastSplineEndVelocityBeforeBuilder);
        }

        public Untilable precomputedFromLastTarget() {
            return new DoSplineToConfig(
                target,
                headingStrategy,
                endVelocity,
                motionConstraints,
                waypoints,
                lastSplineTargetBeforeBuilder,
                lastSplineEndVelocityBeforeBuilder,
                lastSplineTargetBeforeBuilder,
                lastSplineEndVelocityBeforeBuilder);
        }

        @Override
        public Action asAction(HostAction host, ActionContext context, BooleanPredicate conditionModifier) {
            return new Action(host, context, conditionModifier) {
                HolonomicDriveController controller;
                Trajectory trajectory;
                double startTimeSeconds;
                LinearVelocity endVelocityX;
                LinearVelocity endVelocityY;

                @Override
                protected void initialize() {
                    ProfiledPIDController rotationController = new ProfiledPIDController(
                        CONSTANTS.getRotationalKp(),
                        CONSTANTS.getRotationalKi(),
                        CONSTANTS.getRotationalKd(),
                        CONSTANTS.getAutoRotationMotionConstraints());
                    rotationController.enableContinuousInput(-Math.PI, Math.PI);

                    controller = new HolonomicDriveController(
                        new PIDController(CONSTANTS.getLinearKp(), CONSTANTS.getLinearKi(), CONSTANTS.getLinearKd()),
                        new PIDController(CONSTANTS.getLinearKp(), CONSTANTS.getLinearKi(), CONSTANTS.getLinearKd()),
                        rotationController);

                    if (precomputedTrajectory != null) {
                        trajectory = precomputedTrajectory;
                    }
                    else {
                        Translation2d currentLocation = io.inputs.position.getTranslation();

                        ChassisSpeeds chassisSpeeds = io.inputs.velocityMetresAndRadiansPerSec;
                        LinearVelocity startVelocity = Units.MetersPerSecond.of(
                            Math.hypot(chassisSpeeds.vxMetersPerSecond, chassisSpeeds.vyMetersPerSecond));

                        trajectory = computeTrajectory(currentLocation, startVelocity);
                    }

                    Rotation2d deltaDirection = target.minus(trajectory.getInitialPose().getTranslation()).getAngle();
                    endVelocityX = endVelocity.times(deltaDirection.getCos());
                    endVelocityY = endVelocity.times(deltaDirection.getSin());

                    startTimeSeconds = Timer.getFPGATimestamp();

                    io.logPlannedTrajectory(trajectory);
                }

                @Override
                protected void execute() {
                    Pose2d currentPosition = io.inputs.position;
                    lastHeadingForMovement = headingStrategy.getTargetHeading(trajectory, Timer.getFPGATimestamp() - startTimeSeconds);

                    Trajectory.State desiredState = trajectory.sample(Timer.getFPGATimestamp() - startTimeSeconds);
                    io.logTargetPosition(new Pose2d(desiredState.poseMeters.getTranslation(), lastHeadingForMovement));

                    io.driveWithVelocity(controller.calculate(currentPosition, desiredState, lastHeadingForMovement));
                }

                @Override
                protected void end() {
                    lastHeadingForMovement = headingStrategy.getTargetHeading(trajectory, trajectory.getTotalTimeSeconds());
                    io.driveWithVelocity(new ChassisSpeeds(endVelocityX, endVelocityY, Units.RadiansPerSecond.zero()));

                    io.logPlannedTrajectory(null);
                    io.logTargetPosition(null);
                }

                @Override
                protected boolean isFinished() {
                    double timeElapsedSeconds = Timer.getFPGATimestamp() - startTimeSeconds;

                    if (endVelocity.gt(Units.MetersPerSecond.zero())) {
                        return timeElapsedSeconds >= trajectory.getTotalTimeSeconds();
                    }
                    else {
                        Pose2d currentPosition = io.inputs.position;

                        return target.minus(currentPosition.getTranslation()).getNorm() < CONSTANTS.getPositionToleranceMetres()
                            && Math.abs(
                                headingStrategy.getTargetHeading(trajectory, trajectory.getTotalTimeSeconds())
                                    .minus(currentPosition.getRotation())
                                    .getRadians())
                                < CONSTANTS.getRotationToleranceRadians()
                            && timeElapsedSeconds >= trajectory.getTotalTimeSeconds();
                    }
                }
            };
        }
    }

    public Untilable doPathTo(Trajectory trajectory, Function<Translation2d, Rotation2d> targetHeadingFromLocation) {
        return (host, context, conditionModifier) -> new Action(host, context, conditionModifier) {
            HolonomicDriveController controller;
            double startTimeSeconds;
            double endVelocityMetresPerSec;
            double endVelocityXMetresPerSec, endVelocityYMetresPerSec;

            @Override
            protected void initialize() {
                ProfiledPIDController rotationController = new ProfiledPIDController(
                    CONSTANTS.getRotationalKp(),
                    CONSTANTS.getRotationalKi(),
                    CONSTANTS.getRotationalKd(),
                    CONSTANTS.getAutoRotationMotionConstraints());
                rotationController.enableContinuousInput(-Math.PI, Math.PI);

                controller = new HolonomicDriveController(
                    new PIDController(CONSTANTS.getLinearKp(), CONSTANTS.getLinearKi(), CONSTANTS.getLinearKd()),
                    new PIDController(CONSTANTS.getLinearKp(), CONSTANTS.getLinearKi(), CONSTANTS.getLinearKd()),
                    rotationController);

                var states = trajectory.getStates();
                var lastState = states.get(states.size() - 1);
                double endAngleRadians = lastState.poseMeters.getRotation().getRadians();
                endVelocityMetresPerSec = lastState.velocityMetersPerSecond;
                endVelocityXMetresPerSec = Math.cos(endAngleRadians) * endVelocityMetresPerSec;
                endVelocityYMetresPerSec = Math.sin(endAngleRadians) * endVelocityMetresPerSec;

                startTimeSeconds = Timer.getFPGATimestamp();
            }

            @Override
            protected void execute() {
                Pose2d currentPosition = io.inputs.position;

                io.driveWithVelocity(
                    controller.calculate(
                        currentPosition,
                        trajectory.sample(Timer.getFPGATimestamp() - startTimeSeconds),
                        targetHeadingFromLocation.apply(currentPosition.getTranslation())));
            }

            @Override
            protected void end() {
                io.driveWithVelocity(new ChassisSpeeds(endVelocityXMetresPerSec, endVelocityYMetresPerSec, 0));
            }

            @Override
            protected boolean isFinished() {
                Pose2d currentPosition = io.inputs.position;
                double timeElapsedSeconds = Timer.getFPGATimestamp() - startTimeSeconds;
                Translation2d target = trajectory.sample(timeElapsedSeconds).poseMeters.getTranslation();

                return target.minus(currentPosition.getTranslation()).getNorm()
                    < CONSTANTS.getPositionToleranceMetres() * (endVelocityMetresPerSec == 0 ? 1 : 2)
                    && Math.abs(targetHeadingFromLocation.apply(target).minus(currentPosition.getRotation()).getRadians())
                        < CONSTANTS.getRotationToleranceRadians()
                    && timeElapsedSeconds >= trajectory.getTotalTimeSeconds();
            }
        };
    }

    public Actionable doTurnTo(Rotation2d targetAngle) {
        return (host, context) -> new Action(host, context) {
            ProfiledPIDController controller;

            @Override
            protected void initialize() {
                controller = new ProfiledPIDController(
                    CONSTANTS.getRotationalKp(),
                    CONSTANTS.getRotationalKi(),
                    CONSTANTS.getRotationalKd(),
                    CONSTANTS.getAutoRotationMotionConstraints());

                controller.enableContinuousInput(-Math.PI, Math.PI);
                controller.reset(io.inputs.position.getRotation().getRadians());
                controller.setGoal(targetAngle.getRadians());
                controller.setTolerance(CONSTANTS.getRotationToleranceRadians());
            }

            @Override
            protected void execute() {
                io.driveWithVelocity(new ChassisSpeeds(0, 0, controller.calculate(io.inputs.position.getRotation().getRadians())));
            }

            @Override
            protected void end() {
                io.driveWithVelocity(new ChassisSpeeds(0, 0, 0));
            }

            @Override
            protected boolean isFinished() {
                return controller.atGoal();
            }
        };
    }

    public TrajectoryConfig createTrajectoryConfig(LinearMotionConstraints motionConstraints) {
        return new TrajectoryConfig(motionConstraints.velocity(), motionConstraints.acceleration()).setKinematics(io.getKinematics());
    }

    public TrajectoryConfig createTrajectoryConfig() {
        return createTrajectoryConfig(new LinearMotionConstraints(CONSTANTS.getMaxLinearVelocity(), CONSTANTS.getMaxAcceleration()));
    }
}

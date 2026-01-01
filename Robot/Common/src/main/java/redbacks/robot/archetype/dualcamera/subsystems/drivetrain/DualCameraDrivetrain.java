package redbacks.robot.archetype.dualcamera.subsystems.drivetrain;

import static redbacks.field.FieldLocations.APRIL_TAGS;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.Map;
import java.util.stream.Stream;
import arachne4.lib.Constants;
import arachne4.lib.game.GameState;
import arachne4.lib.math.Interpolators;
import arachne4.lib.scheduler.Scheduler;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import redbacks.field.FieldLocations;
import redbacks.field.GameConstants;
import redbacks.field.Reef;
import redbacks.field.Reef.Pole;
import redbacks.lib.hardware.vision.limelight.MegatagData;
import redbacks.lib.hardware.vision.limelight.RawFiducialData;
import redbacks.robot.archetype.dualcamera.DualCameraIOProvider;
import redbacks.robot.archetype.dualcamera.DualCameraRobot;
import redbacks.robot.subsystems.drivetrain.CommonDrivetrain;
import redbacks.robot.subsystems.drivetrain.behaviours.AimAtPointBehaviour;
import redbacks.robot.subsystems.drivetrain.behaviours.DrivetrainBehaviour;
import redbacks.robot.subsystems.drivetrain.behaviours.SnapToAngleBehaviour;

public abstract class DualCameraDrivetrain extends CommonDrivetrain {
    private static final DualCameraConstants CAMERA_CONSTANTS = Constants.get(DualCameraConstants.class);

    private final CameraIO cameraIO;

    protected final DualCameraRobot robot;

    protected final AimAtPointBehaviour aimAtReefCenterBehaviour;
    protected final AimAtPointBehaviour aimAtLeftPolesBehaviour, aimAtRightPolesBehaviour;
    protected final AimAtPointBehaviour aimAtReefAlgae;

    protected final SnapToAngleBehaviour alignToHumanPlayerBehaviour;

    public DualCameraDrivetrain(DualCameraRobot robot, DualCameraIOProvider io) {
        super(robot, io);

        this.robot = robot;

        this.cameraIO = io.getCameraIO();

        this.aimAtReefCenterBehaviour = new AimAtPointBehaviour(this.io, FieldLocations.REEF.getCenter());

        this.aimAtLeftPolesBehaviour = new AimAtPointBehaviour(
            this.io,
            () -> FieldLocations.REEF
                .getPoleCoord(
                    FieldLocations.REEF.getClosestPoleToPoint(this.io.inputs.position.getTranslation(), Pole.LEFT_POLES),
                    Reef.POLE_CENTER_TO_L4_CENTER));

        this.aimAtRightPolesBehaviour = new AimAtPointBehaviour(
            this.io,
            () -> FieldLocations.REEF
                .getPoleCoord(
                    FieldLocations.REEF.getClosestPoleToPoint(this.io.inputs.position.getTranslation(), Pole.RIGHT_POLES),
                    Reef.POLE_CENTER_TO_L4_CENTER));

        InterpolatingTreeMap<Distance, Rotation2d> headingToHpStationFromY = Interpolators
            .interpolateOver(
                Interpolators.forMeasure(),
                Interpolators.forRotation2d,
                Map.of(
                // @formatter:off
                    Units.Meters.of(1.5), FieldLocations.HP_LEFT.unitNormal.getAngle(),
                    Units.Meters.of(-1.5), FieldLocations.HP_RIGHT.unitNormal.getAngle()));
                // @formatter:on

        this.alignToHumanPlayerBehaviour = new SnapToAngleBehaviour(
            this.io,
            () -> {
                Pose2d position = this.io.inputs.position;
                return position.getX() > 3
                    ? FieldLocations.REEF.getCenter().minus(position.getTranslation()).getAngle()
                    : headingToHpStationFromY.get(position.getMeasureY());
            });

        this.aimAtReefAlgae = new AimAtPointBehaviour(
            this.io,
            () -> FieldLocations.REEF
                .getAlgaeCoord(
                    FieldLocations.REEF.getClosestAlgaeToPoint(this.io.inputs.position.getTranslation())));
    }

    {
        registerHandler(Scheduler.EXECUTE, GameState.DRIVER_CONTROLLED_STATES, this::manageDrivingModes);
    }
    protected abstract void manageDrivingModes();

    @Override
    protected void displayOdometry() {
        super.displayOdometry();

        SmartDashboard.putBoolean(
            "Left camera sees AprilTag",
            cameraIO.inputs.leftMegatag2 != null && cameraIO.inputs.leftMegatag2.nVisibleTags() > 0);

        SmartDashboard.putBoolean(
            "Right camera sees AprilTag",
            cameraIO.inputs.rightMegatag2 != null && cameraIO.inputs.rightMegatag2.nVisibleTags() > 0);

        List<Double> rightTagIds = new ArrayList<>();
        for (RawFiducialData record : cameraIO.inputs.rightRawFiducialData) {
            rightTagIds.add((double) record.tagId());
        }
        SmartDashboard.putNumberArray("Right camera AprilTags", rightTagIds.toArray(Double[]::new));

        List<Double> leftTagIds = new ArrayList<>();
        for (RawFiducialData record : cameraIO.inputs.leftRawFiducialData) {
            leftTagIds.add((double) record.tagId());
        }
        SmartDashboard.putNumberArray("Left camera AprilTags", leftTagIds.toArray(Double[]::new));

        SmartDashboard.putNumber(
            "Corals To Reef",
            (getDistanceToTarget().in(Units.Meters) - GameConstants.FLAT_AGAINST_REEF_DISTANCE.in(Units.Meters))
                / GameConstants.CORAL_OUTER_DIAMETER.in(Units.Meters));
    }

    {
        registerHandler(Scheduler.EXECUTE, GameState.DRIVER_CONTROLLED_STATES, this::updateOdometryFromVisionTeleop);
    }
    private void updateOdometryFromVisionTeleop() {
        updateOdometryFromSingleCameraMegatag(cameraIO.inputs.leftMegatag2);
        updateOdometryFromSingleCameraMegatag(cameraIO.inputs.rightMegatag2);
    }

    {
        registerHandler(Scheduler.EXECUTE, GameState.AUTO, this::updateOdometryFromVisionAuto);
    }
    private void updateOdometryFromVisionAuto() {
        updateOdometryFromSingleCameraFiducials(CAMERA_CONSTANTS.rightCameraOffsetFromRobot(), cameraIO.inputs.rightRawFiducialData);
    }

    private void updateOdometryFromSingleCameraMegatag(MegatagData megatagData) {
        if (megatagData == null || megatagData.nVisibleTags() == 0) return;

        io.addVisionMeasurementWithStdDev(
            megatagData.fieldRelativePose(),
            megatagData.timestampSeconds(),
            CAMERA_CONSTANTS.poseStdDevMetres());
    }

    private void updateOdometryFromSingleCameraFiducials(Pose3d cameraOffset, RawFiducialData[] rawFiducialsData) {
        if (rawFiducialsData == null || rawFiducialsData.length == 0) return;

        // Select the best tag
        RawFiducialData closestTagData = getClosestTag(rawFiducialsData);
        Pose3d tagPose = APRIL_TAGS.get(closestTagData.tagId()).in(DriverStation.getAlliance().orElse(Alliance.Red));

        // Calculate camera's position relative to tag
        double tagToCameraHeightDifference = cameraOffset.getZ() - tagPose.getTranslation().getZ();
        double planarDistanceToTag = Math.sqrt(Math.pow(closestTagData.distanceToTag(), 2) - Math.pow(tagToCameraHeightDifference, 2));

        Translation2d cameraToTagFieldRelative = new Translation2d(
            planarDistanceToTag,
            Rotation2d.fromRadians(
                io.inputs.position.getRotation().getRadians()
                    - Math.toRadians(closestTagData.txnc())
                    + cameraOffset.getRotation().toRotation2d().getRadians()));

        // Calculate camera's position relative to robot
        Translation2d cameraOffsetFieldRelative = cameraOffset.getTranslation()
            .toTranslation2d()
            .rotateBy(io.inputs.position.getRotation());

        // Calculate robot's position relative to tag
        Pose2d fieldRelativePose = new Pose2d(
            tagPose.getTranslation()
                .toTranslation2d()
                .minus(cameraToTagFieldRelative)
                .minus(cameraOffsetFieldRelative),
            io.inputs.position.getRotation());

        io.addVisionMeasurementWithStdDev(fieldRelativePose, closestTagData.timestampSeconds(), CAMERA_CONSTANTS.poseStdDevMetres());
    }

    private RawFiducialData getClosestTag(RawFiducialData[] rawFiducialData) {
        return Stream.of(rawFiducialData)
            .min(Comparator.comparingDouble(RawFiducialData::distanceToTag))
            .get();
    }

    protected Translation2d getClosestPosition(Translation2d... positions) {
        return Stream.of(positions)
            .min(Comparator.comparingDouble(position -> position.getDistance(io.inputs.position.getTranslation())))
            .get();
    }

    public Distance getDistanceToTarget() {
        DrivetrainBehaviour currentBehaviour = behaviour.getCurrentMode();
        if (currentBehaviour == aimAtReefCenterBehaviour || !(currentBehaviour instanceof AimAtPointBehaviour)) {
            // The center of the reef is never an actual target, just a convenient approximation until we lock onto a specific pole
            return Units.Meters.of(0);
        }

        return ((AimAtPointBehaviour) currentBehaviour).getDistanceToTarget();
    }

    public boolean canLeftCameraSeeAnyTag() {
        return cameraIO.inputs.leftRawFiducialData.length > 0;
    }

    public boolean canRightCameraSeeAnyTag() {
        return cameraIO.inputs.rightRawFiducialData.length > 0;
    }

    public boolean canLeftCameraSeeTag(int tagId) {
        return Arrays.stream(cameraIO.inputs.leftRawFiducialData).anyMatch(data -> data.tagId() == tagId);
    }

    public boolean canRightCameraSeeTag(int tagId) {
        return Arrays.stream(cameraIO.inputs.rightRawFiducialData).anyMatch(data -> data.tagId() == tagId);
    }
}

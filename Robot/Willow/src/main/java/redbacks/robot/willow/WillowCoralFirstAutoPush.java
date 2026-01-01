package redbacks.robot.willow;

import static arachne4.lib.sequences.Actionable.*;
import static redbacks.field.FieldLocations.*;
import static redbacks.lib.math.trajectories.HeadingControlUtils.interpolateHeadingOnX;
import static redbacks.robot.willow.subsystems.drivetrain.WillowDrivetrainConstants.ROBOT_OFFSET_X_FROM_EDGE;
import java.util.Optional;
import java.util.function.Function;
import arachne4.lib.sequences.Actionable;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import redbacks.field.Reef.Algae;
import redbacks.lib.math.characteristics.MotionConstraints.AngularMotionConstraints;
import redbacks.robot.Objective;
import redbacks.robot.archetype.armbased.subsystems.arm.Arm.ArmAngles;
import redbacks.robot.archetype.armbased.subsystems.arm.Arm.ArmMotionConstraints;
import redbacks.robot.willow.subsystems.arm.WillowArmConstants;

// @formatter:off
public class WillowCoralFirstAutoPush {
    private static final Pose2d STARTING_POS = new Pose2d(
        STARTING_LINE_CENTER_X.in(Units.Meters) - ROBOT_OFFSET_X_FROM_EDGE.in(Units.Meters),
        0,
        Rotation2d.fromDegrees(180));

    public static Function<Willow, Actionable> createForAlliance(Alliance alliance) {
        return (robot) -> SEQUENCE(
            DO(() -> robot.drivetrain.setPosition(STARTING_POS)),

            // push robot
            robot.drivetrain.doMoveTo(new Translation2d(STARTING_POS.getX()+0.5,0)),

            // first Algae
            robot.arm.doSetTarget(
                Objective.ALGAE_FROM_REEF,
                WillowArmConstants.DESCORE_ALGAE_L2.plus(new ArmAngles(Units.Degrees.of(0), Units.Degrees.of(4.5))),
                Optional.empty()),
            robot.drivetrain
                .doMoveTo(REEF.getAlgaeCoord(Algae.L2_GH, Units.Meters.of(1)))
                .withHeading(REEF.getAlgaeAngle(Algae.L2_GH).plus(Rotation2d.k180deg))
                .withMaxVelocity(Units.MetersPerSecond.of(3))
                .withEndVelocity(Units.MetersPerSecond.of(1))
                .precomputedWithStartPosition(STARTING_POS.getTranslation()),
            DO(robot.shooter::intake),
            robot.drivetrain
                .doMoveTo(REEF.getAlgaeCoord(Algae.L2_GH, Units.Meters.of(0.5)))
                .withMaxVelocity(Units.MetersPerSecond.of(1))
                .withHeading(REEF.getAlgaeAngle(Algae.L2_GH).plus(Rotation2d.k180deg))
                .precomputedFromLastTarget()
                .UNTIL(() -> {
                    double startTime = Timer.getFPGATimestamp();
                    return atTarget -> robot.intake.hasCoral() || Timer.getFPGATimestamp() - startTime > 1.5;
                }),

            // Move Back And Score Preload L3
            robot.drivetrain.doMoveTo(REEF.getAlgaeCoord(Algae.L2_GH, Units.Meters.of(0.5)).plus(new Translation2d(0.6, -0.05))),
            robot.arm.doSetTarget(Objective.ALGAE_FROM_REEF,
                new ArmAngles(Units.Degrees.of(99), Units.Degrees.of(53)),
                Optional.of(new ArmMotionConstraints(
                        new AngularMotionConstraints(Units.RotationsPerSecond.of(0.75), Units.RotationsPerSecondPerSecond.of(0.75)),
                        new AngularMotionConstraints(Units.RotationsPerSecond.of(0.75), Units.RotationsPerSecondPerSecond.of(0.75))))),
            WAIT(Units.Seconds.of(0.2)),
            robot.drivetrain
                .doMoveTo(REEF.getAlgaeCoord(Algae.L2_GH, Units.Meters.of(0.5)).plus(new Translation2d(0, 0.01)))
                .withMaxVelocity(Units.MetersPerSecond.of(0.65))
                .precomputedFromLastTarget(),

            // Outtake Preload
            WAIT(Units.Seconds.of(0.3)),
            DO(robot.intake::scorePreload),
            WAIT(Units.Seconds.of(0.6)),
            DO(robot.intake::stop),

            // Shoot First Algae
            SPLIT(
                robot.drivetrain
                    .doMoveTo(new Translation2d(STARTING_LINE_CENTER_X.in(Units.Meters) - 0.55, 1.5))
                    .withWaypoints(REEF.getAlgaeCoord(Algae.L2_GH, Units.Meters.of(0.5)).plus(new Translation2d(0.8, 0)))
                    .withHeading(interpolateHeadingOnX(robot,
                        REEF.getAlgaeCoord(Algae.L2_GH), Rotation2d.fromDegrees(-180),
                        new Translation2d(STARTING_LINE_CENTER_X.in(Units.Meters) - 0.25, 1), Rotation2d.fromDegrees(-155)))
            )
            .AND(
                SEQUENCE(
                    WAIT(Units.Seconds.of(0.3)),
                    robot.arm.doSetTarget(Objective.ALGAE_SHOOT, new ArmAngles(Units.Degrees.of(113), Units.Degrees.of(108)), Optional.empty()),
                    WAIT().UNSAFE_UNTIL(() -> robot.arm.getAngles().upperPivot().in(Units.Degrees) > 101),
                    WAIT(Units.Seconds.of(0.5)),
                    DO(robot.shooter::shoot),
                    WAIT(Units.Seconds.of(0.4)),
                    DO(robot.shooter::stop)
                )
            ),

            // Second Algae
            robot.arm.doSetTarget(Objective.ALGAE_FROM_REEF,
                new ArmAngles(
                    WillowArmConstants.DESCORE_ALGAE_L3.lowerPivot().plus(Units.Degrees.of(30)),
                    WillowArmConstants.DESCORE_ALGAE_L3.upperPivot()), Optional.empty()),
            robot.drivetrain
                .doMoveTo(REEF.getAlgaeCoord(Algae.L3_IJ, Units.Meters.of(1)))
                .withWaypoints(REEF.getAlgaeCoord(Algae.L3_IJ, Units.Meters.of(1.5)).plus(new Translation2d(1, 0)))
                .withHeading(interpolateHeadingOnX(robot,
                    new Translation2d(STARTING_LINE_CENTER_X.in(Units.Meters) - 0.25, 1), Rotation2d.fromDegrees(-155),
                    REEF.getAlgaeCoord(Algae.L3_IJ).plus(new Translation2d(2, 0)), REEF.getAlgaeAngle(Algae.L3_IJ).plus(Rotation2d.k180deg)))
                .withEndVelocity(Units.MetersPerSecond.of(1))
                .precomputedFromLastTarget(),

            // Bring Arm Up To Intake
            robot.arm.doSetTarget(Objective.ALGAE_FROM_REEF,
                WillowArmConstants.DESCORE_ALGAE_L3.plus(new ArmAngles(Units.Degrees.of(0), Units.Degrees.of(-2))),
                Optional.empty()),
            DO(robot.shooter::intake),
            robot.drivetrain
                .doMoveTo(REEF.getAlgaeCoord(Algae.L3_IJ, Units.Meters.of(0.05)))
                .withMaxVelocity(Units.MetersPerSecond.of(1))
                .withHeading(REEF.getAlgaeAngle(Algae.L3_IJ).plus(Rotation2d.k180deg))
                .precomputedFromLastTarget()
                .UNTIL(() -> {
                    double startTime = Timer.getFPGATimestamp();
                    return atTarget -> robot.intake.hasCoral() || Timer.getFPGATimestamp() - startTime > 2;
                }),
            SPLIT(
                SEQUENCE(
                    // Move Arm Up To Not Catch On Reef
                    robot.arm.doSetTarget(Objective.ALGAE_FROM_REEF,WillowArmConstants.DESCORE_ALGAE_L3.plus(new ArmAngles(Units.Degrees.of(0), Units.Degrees.of(2))), Optional.empty()),
                    robot.drivetrain
                        .doMoveTo(new Translation2d(STARTING_LINE_CENTER_X.in(Units.Meters) - 0.5, 1.5))
                        .withWaypoints(REEF.getAlgaeCoord(Algae.L3_IJ, Units.Meters.of(1)))
                        .withHeading(interpolateHeadingOnX(robot,
                            REEF.getAlgaeCoord(Algae.L3_IJ), REEF.getAlgaeAngle(Algae.L3_IJ).minus(Rotation2d.k180deg),
                            new Translation2d(STARTING_LINE_CENTER_X.in(Units.Meters) - 0.7, 1.5), Rotation2d.fromDegrees(162 - 360)))
                )
            )
            .AND(
                SEQUENCE(
                    // Shoot Ball
                    WAIT(Units.Seconds.of(0.3)),
                    robot.arm.doSetTarget(Objective.ALGAE_SHOOT, new ArmAngles(Units.Degrees.of(116), Units.Degrees.of(109)), Optional.empty()),
                    WAIT().UNSAFE_UNTIL(() -> robot.arm.getAngles().upperPivot().in(Units.Degrees) > 105),
                    WAIT(Units.Seconds.of(0.2)),
                    DO(robot.shooter::shoot),
                    WAIT(Units.Seconds.of(0.4)),
                    DO(robot.shooter::stop)
                )
            ),

            // Third Algae
            robot.arm.doSetTarget(Objective.ALGAE_FROM_REEF,
                new ArmAngles(
                    WillowArmConstants.DESCORE_ALGAE_L3.lowerPivot().plus(Units.Degrees.of(30)),
                    WillowArmConstants.DESCORE_ALGAE_L3.upperPivot()),
                Optional.empty()),
            robot.drivetrain
                .doMoveTo(REEF.getAlgaeCoord(Algae.L3_EF, Units.Meters.of(0.6)).plus(new Translation2d(0.15, 0)))
                .withWaypoints(REEF.getAlgaeCoord(Algae.L3_EF, Units.Meters.of(1)).plus(new Translation2d(1, 0)))
                .withHeading(interpolateHeadingOnX(robot,
                    new Translation2d(STARTING_LINE_CENTER_X.in(Units.Meters) - 0.25, 1), Rotation2d.fromDegrees(170),
                    REEF.getAlgaeCoord(Algae.L3_EF).plus(new Translation2d(1, 0)), REEF.getAlgaeAngle(Algae.L3_EF).plus(Rotation2d.k180deg)))
                .withEndVelocity(Units.MetersPerSecond.of(1))
                .precomputedFromLastTarget(),
            DO(robot.arm::goToDescoreAlgaeFromL3),
            DO(robot.shooter::intake),
            robot.drivetrain
                .doMoveTo(REEF.getAlgaeCoord(Algae.L3_EF, Units.Meters.of(0.05)).plus(new Translation2d(0.15, -0.1)))
                .withMaxVelocity(Units.MetersPerSecond.of(1))
                .withHeading(REEF.getAlgaeAngle(Algae.L3_EF).plus(Rotation2d.k180deg))
                .precomputedFromLastTarget()
                .UNTIL(() -> {
                    double startTime = Timer.getFPGATimestamp();
                    return atTarget -> robot.intake.hasCoral() || Timer.getFPGATimestamp() - startTime > 2;
                }),

            // Move To Barge and Shoot (Avoids Ending On Starting Line)
            SPLIT(
                SEQUENCE(
                    robot.arm.doSetTarget(Objective.ALGAE_FROM_REEF,WillowArmConstants.DESCORE_ALGAE_L3.plus(new ArmAngles(Units.Degrees.of(0), Units.Degrees.of(2))), Optional.empty()),
                    robot.drivetrain
                        .doMoveTo(new Translation2d(STARTING_LINE_CENTER_X.in(Units.Meters) - 1, 0))
                        .withWaypoints(REEF.getAlgaeCoord(Algae.L3_EF, Units.Meters.of(0.4)).plus(new Translation2d(1, -0.5)))
                        .withMaxVelocity(Units.MetersPerSecond.of(2))
                        .withHeading(interpolateHeadingOnX(robot,
                            REEF.getAlgaeCoord(Algae.L3_EF).plus(new Translation2d(0.3, 0)), REEF.getAlgaeAngle(Algae.L3_EF).plus(Rotation2d.k180deg),
                            new Translation2d(STARTING_LINE_CENTER_X.in(Units.Meters) - 1, 0), Rotation2d.fromDegrees(45)))
                )
            )
            .AND(
                SEQUENCE(
                    WAIT(Units.Seconds.of(0.3)),
                    robot.arm.doSetTarget(Objective.ALGAE_SHOOT, WillowArmConstants.SHOOT_POSITION, Optional.empty()),
                    WAIT().UNSAFE_UNTIL(() -> robot.arm.getAngles().upperPivot().in(Units.Degrees) > 50)
                )
            )
        );
    }
}

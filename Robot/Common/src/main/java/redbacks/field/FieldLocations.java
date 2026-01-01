package redbacks.field;

import static arachne4.lib.math.geometry.FieldCoordinateSystem.*;
import java.util.LinkedHashMap;
import arachne4.lib.game.AllianceSpecific;
import arachne4.lib.math.geometry.FieldCoordinateSystem;
import arachne4.lib.math.geometry.FieldCoordinateSystem.CoordinateConvention;
import arachne4.lib.math.geometry.Line2d;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;

public final class FieldLocations {

    // ----------------------------------------
    // Field Dimensions
    // ----------------------------------------

    // 57 ft. 6⅞ in.
    public static final Distance FIELD_LENGTH = Units.Feet.of(57)
        .plus(Units.Inches.of(6.875));

    // 26 ft. 5 in.
    public static final Distance FIELD_WIDTH = Units.Feet.of(26)
        .plus(Units.Inches.of(5));

    public static final Translation2d FIELD_CENTER = new Translation2d(FIELD_LENGTH.div(2), Units.Feet.zero());

    public static final FieldCoordinateSystem FIELD_COORDINATE_SYSTEM = new FieldCoordinateSystem(FIELD_LENGTH, FIELD_WIDTH);

    public static final AllianceSpecific<CoordinateConvention> COORDINATE_CONVENTIONS = AllianceSpecific
        .forRed(RED_WALL_CENTER_ORIGIN)
        .forBlue(BLUE_WALL_CENTER_ORIGIN);

    // ----------------------------------------
    // Reefs
    // ----------------------------------------

    public static final Reef REEF = new Reef(new Pose2d(Units.Inches.of(144 + 65.49 / 2), Units.Inches.zero(), Rotation2d.kZero));
    public static final Reef OPPONENT_REEF = new Reef(
        new Pose2d(FIELD_LENGTH.minus(Units.Inches.of(144 + 65.49 / 2)), Units.Inches.zero(), Rotation2d.fromDegrees(180)));

    // ----------------------------------------
    // Staging locations
    // ----------------------------------------

    private static final Distance STAGING_OFFSET_Y = Units.Inches.of(72);
    public static final Translation2d STAGING_CENTER = new Translation2d(Units.Inches.of(48), Units.Inches.zero()),
            STAGING_LEFT = STAGING_CENTER.plus(new Translation2d(Units.Inches.zero(), STAGING_OFFSET_Y)),
            STAGING_RIGHT = STAGING_CENTER.minus(new Translation2d(Units.Inches.zero(), STAGING_OFFSET_Y));

    // ----------------------------------------
    // Barge zone, starting line and processor
    // ----------------------------------------

    public static final Distance STARTING_LINE_THICKNESS = Units.Inches.of(2),
            STARTING_LINE_CENTER_X = Units.Inches.of(144)
                .plus(Reef.FACE_TO_FACE_DIAMETER)
                .plus(Units.Inches.of(88))
                .plus(STARTING_LINE_THICKNESS.div(2));

    public static final Distance BARGE_ZONE_DEPTH = Units.Inches.of(46),
            BARGE_ZONE_WIDTH = Units.Inches.of(146.5);

    public static final Distance BARGE_ZONE_MIN_X = FIELD_LENGTH
        .div(2)
        .minus(BARGE_ZONE_DEPTH.div(2));

    public static final Distance BARGE_ZONE_MAX_X = FIELD_LENGTH
        .div(2)
        .plus(BARGE_ZONE_DEPTH.div(2));

    public static final Distance BARGE_ZONE_MIN_Y = FIELD_WIDTH
        .div(2)
        .minus(BARGE_ZONE_WIDTH);

    public static final Translation2d PROCESSOR = new Translation2d(
        STARTING_LINE_CENTER_X
            .minus(STARTING_LINE_THICKNESS.div(2))
            .minus(Units.Inches.of(61.76)),
        FIELD_WIDTH
            .div(2)
            .unaryMinus());

    public static final Translation2d OPPONENT_PROCESSOR = PROCESSOR.rotateAround(FIELD_CENTER, Rotation2d.k180deg);

    // ----------------------------------------
    // Human player stations
    // ----------------------------------------

    private static final Distance HP_Y_FROM_FIELD_CENTER = Units.Inches.of(109.13),
            HP_MAX_X = STARTING_LINE_CENTER_X
                .minus(STARTING_LINE_THICKNESS.div(2))
                .minus(Units.Inches.of(231.66));

    public static final Line2d HP_LEFT = new Line2d(
        new Translation2d(Units.Inches.zero(), HP_Y_FROM_FIELD_CENTER),
        new Translation2d(HP_MAX_X, FIELD_WIDTH.div(2)),
        true);

    public static final Line2d HP_RIGHT = new Line2d(
        new Translation2d(Units.Inches.zero(), HP_Y_FROM_FIELD_CENTER.unaryMinus()),
        new Translation2d(
            HP_MAX_X,
            FIELD_WIDTH
                .div(2)
                .unaryMinus()),
        false);

    // ----------------------------------------
    // AprilTags
    // @formatter:off
    // ----------------------------------------

    public static final AllianceSpecific<Integer>
        REEF_FRONT_LEFT_APRIL_TAG_ID = AllianceSpecific.forRed(6).forBlue(19),
        REEF_FRONT_APRIL_TAG_ID = AllianceSpecific.forRed(7).forBlue(18),
        REEF_FRONT_RIGHT_APRIL_TAG_ID = AllianceSpecific.forRed(8).forBlue(17),
        REEF_BACK_RIGHT_APRIL_TAG_ID = AllianceSpecific.forRed(9).forBlue(22),
        REEF_BACK_APRIL_TAG_ID = AllianceSpecific.forRed(10).forBlue(21),
        REEF_BACK_LEFT_APRIL_TAG_ID = AllianceSpecific.forRed(11).forBlue(20);

    // Real field locations
    public static final LinkedHashMap<Integer, AllianceSpecific<Pose3d>> APRIL_TAGS = new LinkedHashMap<>()
    {{
        put(1, getAprilTagPosFromWpiCoords(Units.Inches.of(657.37), Units.Inches.of(25.80), Units.Inches.of(58.50), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(126)));
        put(2, getAprilTagPosFromWpiCoords(Units.Inches.of(657.37), Units.Inches.of(291.20), Units.Inches.of(58.50), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(234)));
        put(3, getAprilTagPosFromWpiCoords(Units.Inches.of(455.15), Units.Inches.of(317.15), Units.Inches.of(51.25), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(270)));
        put(4, getAprilTagPosFromWpiCoords(Units.Inches.of(365.20), Units.Inches.of(241.64), Units.Inches.of(73.54), Rotation2d.kZero, Rotation2d.fromDegrees(30), Rotation2d.kZero));
        put(5, getAprilTagPosFromWpiCoords(Units.Inches.of(365.20), Units.Inches.of(75.39), Units.Inches.of(73.54), Rotation2d.kZero, Rotation2d.fromDegrees(30), Rotation2d.kZero));
        put(6, getAprilTagPosFromWpiCoords(Units.Inches.of(530.49), Units.Inches.of(130.17), Units.Inches.of(12.13), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(300)));
        put(7, getAprilTagPosFromWpiCoords(Units.Inches.of(546.87), Units.Inches.of(158.50), Units.Inches.of(12.13), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero));
        put(8, getAprilTagPosFromWpiCoords(Units.Inches.of(530.49), Units.Inches.of(186.83), Units.Inches.of(12.13), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(60)));
        put(9, getAprilTagPosFromWpiCoords(Units.Inches.of(497.77), Units.Inches.of(186.83), Units.Inches.of(12.13), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(120)));
        put(10, getAprilTagPosFromWpiCoords(Units.Inches.of(481.39), Units.Inches.of(158.50), Units.Inches.of(12.13), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(180)));
        put(11, getAprilTagPosFromWpiCoords(Units.Inches.of(497.77), Units.Inches.of(130.17), Units.Inches.of(12.13), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(240)));
        put(12, getAprilTagPosFromWpiCoords(Units.Inches.of(33.51), Units.Inches.of(25.80), Units.Inches.of(58.50), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(54)));
        put(13, getAprilTagPosFromWpiCoords(Units.Inches.of(33.51), Units.Inches.of(291.20), Units.Inches.of(58.50), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(306)));
        put(14, getAprilTagPosFromWpiCoords(Units.Inches.of(325.68), Units.Inches.of(241.64), Units.Inches.of(73.54), Rotation2d.kZero, Rotation2d.fromDegrees(30), Rotation2d.fromDegrees(180)));
        put(15, getAprilTagPosFromWpiCoords(Units.Inches.of(325.68), Units.Inches.of(75.39), Units.Inches.of(73.54), Rotation2d.kZero, Rotation2d.fromDegrees(30), Rotation2d.fromDegrees(180)));
        put(16, getAprilTagPosFromWpiCoords(Units.Inches.of(235.73), Units.Inches.of(-0.15), Units.Inches.of(51.25), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(90)));
        put(17, getAprilTagPosFromWpiCoords(Units.Inches.of(160.39), Units.Inches.of(130.17), Units.Inches.of(12.13), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(240)));
        put(18, getAprilTagPosFromWpiCoords(Units.Inches.of(144.00), Units.Inches.of(158.50), Units.Inches.of(12.13), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(180)));
        put(19, getAprilTagPosFromWpiCoords(Units.Inches.of(160.39), Units.Inches.of(186.83), Units.Inches.of(12.13), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(120)));
        put(20, getAprilTagPosFromWpiCoords(Units.Inches.of(193.10), Units.Inches.of(186.83), Units.Inches.of(12.13), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(60)));
        put(21, getAprilTagPosFromWpiCoords(Units.Inches.of(209.49), Units.Inches.of(158.50), Units.Inches.of(12.13), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero));
        put(22, getAprilTagPosFromWpiCoords(Units.Inches.of(193.10), Units.Inches.of(130.17), Units.Inches.of(12.13), Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(300)));
    }};

    // @formatter:on

    private static AllianceSpecific<Pose3d> getAprilTagPosFromWpiCoords(
            Distance x,
            Distance y,
            Distance z,
            Rotation2d roll,
            Rotation2d pitch,
            Rotation2d yaw) {
        return AllianceSpecific.forAlliance(
            alliance -> FIELD_COORDINATE_SYSTEM.convert(
                new Pose3d(
                    new Translation3d(x, y, z),
                    new Rotation3d(roll.getRadians(), pitch.getRadians(), yaw.getRadians())),
                DEFAULT_ORIGIN,
                COORDINATE_CONVENTIONS.in(alliance)));
    }
}

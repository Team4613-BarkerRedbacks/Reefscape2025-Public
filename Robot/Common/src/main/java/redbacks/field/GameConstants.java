package redbacks.field;

import static redbacks.field.FieldLocations.*;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;

public class GameConstants {
    public static final Distance CORAL_OUTER_DIAMETER = Units.Inches.of(4.5);
    public static final Distance CORAL_COMPENSATION_OFFSET = CORAL_OUTER_DIAMETER.times(0.5).unaryMinus();

    public static final Distance FLAT_AGAINST_REEF_DISTANCE = Units.Meters.of(0.0725 + 0.345 + 0.01);

    public static final Distance ONE_CORAL_DISTANCE = FLAT_AGAINST_REEF_DISTANCE.plus(GameConstants.CORAL_OUTER_DIAMETER),
            TWO_CORAL_DISTANCE = ONE_CORAL_DISTANCE.plus(GameConstants.CORAL_OUTER_DIAMETER),
            THREE_CORAL_DISTANCE = TWO_CORAL_DISTANCE.plus(GameConstants.CORAL_OUTER_DIAMETER);

    public static final Translation2d ALGAE_SCORE_RIGHT = new Translation2d(FIELD_LENGTH.div(2), FIELD_WIDTH.div(2).times(0.25));
    public static final Translation2d ALGAE_SCORE_CENTER = new Translation2d(FIELD_LENGTH.div(2), FIELD_WIDTH.div(2).times(0.5));
    public static final Translation2d ALGAE_SCORE_LEFT = new Translation2d(FIELD_LENGTH.div(2), FIELD_WIDTH.div(2).times(0.75));
}

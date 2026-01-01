package arachne4.lib.game;

import java.util.function.Function;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

public class AllianceSpecific<ValueT> {
    private final ValueT valueForRed;
    private final ValueT valueForBlue;

    private AllianceSpecific(ValueT valueForRed, ValueT valueForBlue) {
        this.valueForRed = valueForRed;
        this.valueForBlue = valueForBlue;
    }

    public ValueT in(Alliance alliance) {
        return alliance == Alliance.Blue ? valueForBlue : valueForRed;
    }

    public static <ValueT> AllianceSpecificBuilder<ValueT> forRed(ValueT valueForRed) {
        return new AllianceSpecificBuilder<>(valueForRed);
    }

    public static <ValueT> AllianceSpecific<ValueT> forAlliance(Function<Alliance, ValueT> generator) {
        return new AllianceSpecific<>(generator.apply(Alliance.Red), generator.apply(Alliance.Blue));
    }

    public static class AllianceSpecificBuilder<ValueT> {
        private final ValueT valueForRed;

        private AllianceSpecificBuilder(ValueT valueForRed) {
            this.valueForRed = valueForRed;
        }

        public AllianceSpecific<ValueT> forBlue(ValueT valueForBlue) {
            return new AllianceSpecific<>(this.valueForRed, valueForBlue);
        }
    }
}

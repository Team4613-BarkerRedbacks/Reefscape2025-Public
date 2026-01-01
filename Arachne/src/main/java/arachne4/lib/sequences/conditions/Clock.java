package arachne4.lib.sequences.conditions;

import java.util.function.BooleanSupplier;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;

public class Clock {
    private Clock() {}

    public static BooleanSupplier delay(Time duration) {
        return new RepeatableCondition() {
            long endTime;

            @Override
            protected void initialize() {
                endTime = System.currentTimeMillis() + (long) duration.in(Units.Milliseconds);
            }

            @Override
            protected boolean condition() {
                return System.currentTimeMillis() >= endTime;
            }
        };
    }
}

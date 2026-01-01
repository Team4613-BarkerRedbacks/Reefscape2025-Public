package redbacks.robot;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;

public class CommonConstants {
    public static final String CANIVORE_BUS_NAME = "canivore";

    public static final int CAN_TIMEOUT = 0,
            CANCODER_TIMEOUT = 100,
            CANCODER_STATUS_FRAME_PERIOD = 250,
            REINIT_ATTEMPT_LIMIT = 5;

    public static final Time LOOP_PERIOD = Units.Seconds.of(0.01),
            REINIT_DELAY = Units.Seconds.of(1);
}

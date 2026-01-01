package redbacks.robot.willow.subsystems.candle;

import org.littletonrobotics.junction.AutoLog;
import com.ctre.phoenix.led.Animation;
import arachne4.lib.scheduler.Scheduler;
import redbacks.lib.io.InputsProvider;

public abstract class CandleIO extends InputsProvider<CandleInputsAutoLogged> {
    @AutoLog
    public static class CandleInputs {}

    public CandleIO(Scheduler scheduler) {
        super(scheduler, "Candle", new CandleInputsAutoLogged());
    }

    public void setLeds(int r, int g, int b, int startLed, int numLeds) {}

    public void setAnimations(Animation[] animations) {}

    public void disableLeds() {}

    public static class Empty extends CandleIO {
        public Empty(Scheduler scheduler) {
            super(scheduler);
        }

        @Override
        public void updateInputs() {}

        @Override
        public void setLeds(int r, int g, int b, int startLed, int numLeds) {}

        @Override
        public void setAnimations(Animation[] animations) {}

        @Override
        public void disableLeds() {}
    }
}

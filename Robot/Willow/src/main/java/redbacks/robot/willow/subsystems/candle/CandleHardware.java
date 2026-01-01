package redbacks.robot.willow.subsystems.candle;

import com.ctre.phoenix.led.Animation;
import com.ctre.phoenix.led.CANdle;
import com.ctre.phoenix.led.FireAnimation;
import arachne4.lib.scheduler.SchedulerProvider;

public class CandleHardware extends CandleIO {
    public CandleHardware(SchedulerProvider schedulerProvider) {
        super(schedulerProvider.getScheduler());
    }

    private CANdle candle = new CANdle(0);

    @Override
    public void updateInputs() {}

    @Override
    public void disableLeds() {
        Animation animation1 = new FireAnimation(1, 0.5, 21, 0.6, 0.3, false, 8);
        Animation animation2 = new FireAnimation(1, 0.5, 21, 0.6, 0.3, false, 29);
        setAnimations(
            new Animation[] {
                animation1,
                animation2
            });
        candle.setLEDs(0, 0, 0);
    }

    @Override
    public void setAnimations(Animation[] animations) {
        for (int i = 0; i < animations.length; i++) {
            candle.animate(animations[i], i);
        }
    }

    @Override
    public void setLeds(int r, int g, int b, int startLed, int numLeds) {
        candle.setLEDs(r, g, b, 0, startLed, numLeds);
    }
}

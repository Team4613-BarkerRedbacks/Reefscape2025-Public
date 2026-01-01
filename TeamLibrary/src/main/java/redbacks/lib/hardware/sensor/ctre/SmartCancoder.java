package redbacks.lib.hardware.sensor.ctre;

import java.util.function.Supplier;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Timer;
import redbacks.lib.hardware.sensor.SmartAngleSensor;

public class SmartCancoder implements SmartAngleSensor {
    private static final Time CONFIG_TIMEOUT = Units.Milliseconds.of(50),
            STATUS_FRAME_PERIOD = Units.Milliseconds.of(10);

    private final CANcoder cancoder;

    public SmartCancoder(CANcoder cancoder, Angle offset, boolean inverted, Angle discontinuityPoint) {
        this.cancoder = cancoder;

        MagnetSensorConfigs config = new MagnetSensorConfigs()
            .withAbsoluteSensorDiscontinuityPoint(discontinuityPoint.in(Units.Revolutions))
            .withMagnetOffset(offset)
            .withSensorDirection(inverted ? SensorDirectionValue.Clockwise_Positive : SensorDirectionValue.CounterClockwise_Positive);

        retryOnError(() -> cancoder.getConfigurator().apply(config, CONFIG_TIMEOUT.in(Units.Seconds)), createLabel("Range & Offset"));

        retryOnError(
            () -> cancoder
                .getAbsolutePosition()
                .setUpdateFrequency(1 / STATUS_FRAME_PERIOD.in(Units.Seconds), CONFIG_TIMEOUT.in(Units.Seconds)),
            createLabel("Update Frequency - Position"));

        retryOnError(
            () -> cancoder
                .getVelocity()
                .setUpdateFrequency(1 / STATUS_FRAME_PERIOD.in(Units.Seconds), CONFIG_TIMEOUT.in(Units.Seconds)),
            createLabel("Update Frequency - Velocity"));

        retryOnError(
            () -> cancoder.optimizeBusUtilization(0, CONFIG_TIMEOUT.in(Units.Seconds)),
            createLabel("Bus Utilisation Optimisation"));
    }

    @Override
    public Angle getAngle() {
        return cancoder.getAbsolutePosition().getValue();
    }

    public AngularVelocity getVelocity() {
        return cancoder.getVelocity().getValue();
    }

    private String createLabel(String task) {
        return "CANCoder " + cancoder.getDeviceID() + " [" + task + "]";
    }

    private void retryOnError(Supplier<StatusCode> configure, String label) {
        StatusCode result = configure.get();

        while (result != StatusCode.OK) {
            System.err.println("Configuration of " + label + " failed with result '" + result + "', retrying in 100ms...");
            Timer.delay(0.1);
            result = configure.get();
        }
    }
}

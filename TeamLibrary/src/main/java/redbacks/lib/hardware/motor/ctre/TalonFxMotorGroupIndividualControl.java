package redbacks.lib.hardware.motor.ctre;

import java.util.Collection;
import java.util.List;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicDutyCycle;
import com.ctre.phoenix6.controls.PositionDutyCycle;
import com.ctre.phoenix6.controls.VelocityDutyCycle;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import redbacks.lib.math.characteristics.PidfConfig;

public class TalonFxMotorGroupIndividualControl implements TalonFxMotorGroup {
    private final List<MotorWithConfig> motorsWithConfig;

    public TalonFxMotorGroupIndividualControl(Collection<TalonFX> motors) {
        this.motorsWithConfig = motors.stream()
            .map(MotorWithConfig::new)
            .toList();
    }

    public void setPercentageOutput(DutyCycleOut output) {
        for (var motorWithConfig : motorsWithConfig) motorWithConfig.motor.setControl(output);
    }

    public void setTargetVelocityRps(VelocityDutyCycle output) {
        for (var motorWithConfig : motorsWithConfig) motorWithConfig.motor.setControl(output);
    }

    public void setTargetRotation(MotionMagicDutyCycle output) {
        for (var motorWithConfig : motorsWithConfig) motorWithConfig.motor.setControl(output);
    }

    public void setTargetRotation(PositionDutyCycle output) {
        for (var motorWithConfig : motorsWithConfig) motorWithConfig.motor.setControl(output);
    }

    public Angle getSelectedSensorPosition() {
        return motorsWithConfig.get(0).motor.getRotorPosition().getValue();
    }

    public void setSelectedSensorPosition(Angle position) {
        for (var motorWithConfig : motorsWithConfig) {
            motorWithConfig.motor.setPosition(position);
        }
    }

    public AngularVelocity getSelectedSensorVelocity() {
        return motorsWithConfig.get(0).motor.getRotorVelocity().getValue();
    }

    @Override
    public Current getPrimaryMotorStatorCurrent() {
        return motorsWithConfig.get(0).motor.getStatorCurrent().getValue();
    }

    // We only set the neutral mode of the primary motor - the rest should always be in COAST mode
    public void setNeutralMode(NeutralModeValue neutralMode) {
        var config = new MotorOutputConfigs();

        motorsWithConfig.get(0).motor.getConfigurator().refresh(config);
        config.NeutralMode = neutralMode;

        motorsWithConfig.get(0).motor.getConfigurator().apply(config);
    }

    public void configVelocityConstraints(AngularVelocity velocity, AngularAcceleration acceleration) {
        for (var motorsWithConfig : motorsWithConfig) {
            var config = new MotionMagicConfigs();

            motorsWithConfig.motor.getConfigurator().refresh(config);

            motorsWithConfig.motor.getConfigurator()
                .apply(
                    config
                        .withMotionMagicCruiseVelocity(velocity)
                        .withMotionMagicAcceleration(acceleration));
        }
    }

    public void configPid(PidfConfig config) {
        var pidConfig = new Slot0Configs() {
            {
                kP = config.kP();
                kI = config.kI();
                kD = config.kD();
                kV = config.kF();
            }
        };

        for (var motorWithConfig : motorsWithConfig) motorWithConfig.motor.getConfigurator().apply(pidConfig);
    }

    private static class MotorWithConfig {
        private final TalonFX motor;
        private final FeedbackConfigs feedbackConfigs;

        private MotorWithConfig(TalonFX motor) {
            this.motor = motor;

            feedbackConfigs = new FeedbackConfigs();
            motor.getConfigurator().refresh(feedbackConfigs);

            motor.getStatorCurrent().setUpdateFrequency(Units.Hertz.of(100));
        }
    }
}

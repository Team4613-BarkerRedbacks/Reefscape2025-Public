package redbacks.lib.hardware.motor.ctre;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicDutyCycle;
import com.ctre.phoenix6.controls.PositionDutyCycle;
import com.ctre.phoenix6.controls.VelocityDutyCycle;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import redbacks.lib.math.characteristics.PidfConfig;

public interface TalonFxMotorGroup {
    void setPercentageOutput(DutyCycleOut output);
    void setTargetVelocityRps(VelocityDutyCycle output);
    void setTargetRotation(MotionMagicDutyCycle output);
    void setTargetRotation(PositionDutyCycle output);

    Angle getSelectedSensorPosition();
    void setSelectedSensorPosition(Angle position);

    AngularVelocity getSelectedSensorVelocity();

    Current getPrimaryMotorStatorCurrent();

    void setNeutralMode(NeutralModeValue neutralMode);
    void configPid(PidfConfig config);
    void configVelocityConstraints(AngularVelocity velocity, AngularAcceleration acceleration);
}

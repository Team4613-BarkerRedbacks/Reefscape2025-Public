package redbacks.lib.hardware.motor.ctre;

import java.util.Optional;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicDutyCycle;
import com.ctre.phoenix6.controls.PositionDutyCycle;
import com.ctre.phoenix6.controls.VelocityDutyCycle;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import redbacks.lib.hardware.motor.SmartRotationalMotor;
import redbacks.lib.hardware.motor.SmartWheeledMotor;
import redbacks.lib.math.characteristics.GearRatio;
import redbacks.lib.math.characteristics.MotionConstraints.AngularMotionConstraints;
import redbacks.lib.math.characteristics.PidfConfig;

public class SmartTalonFx {
    private final TalonFxMotorGroup motors;

    private final DutyCycleOut percentageOutputRequest;
    private final MotionMagicDutyCycle motionMagicRequest;
    private final PositionDutyCycle positionRequest;
    private final VelocityDutyCycle velocityRequest;

    public SmartTalonFx(TalonFxMotorGroup motors, boolean useFieldOrientedControl) {
        this.motors = motors;

        this.percentageOutputRequest = new DutyCycleOut(0)
            .withEnableFOC(useFieldOrientedControl)
            .withOverrideBrakeDurNeutral(false)
            .withLimitForwardMotion(false)
            .withLimitReverseMotion(false);

        this.motionMagicRequest = new MotionMagicDutyCycle(0)
            .withEnableFOC(useFieldOrientedControl)
            .withFeedForward(0)
            .withSlot(0)
            .withOverrideBrakeDurNeutral(false)
            .withLimitForwardMotion(false)
            .withLimitReverseMotion(false);

        this.positionRequest = new PositionDutyCycle(0)
            .withVelocity(0)
            .withEnableFOC(useFieldOrientedControl)
            .withFeedForward(0)
            .withSlot(0)
            .withOverrideBrakeDurNeutral(false)
            .withLimitForwardMotion(false)
            .withLimitReverseMotion(false);

        this.velocityRequest = new VelocityDutyCycle(0)
            .withAcceleration(0)
            .withEnableFOC(useFieldOrientedControl)
            .withFeedForward(0)
            .withSlot(0)
            .withOverrideBrakeDurNeutral(false)
            .withLimitForwardMotion(false)
            .withLimitReverseMotion(false);
    }

    public void setPercentageOutput(double power) {
        motors.setPercentageOutput(percentageOutputRequest.withOutput(power));
    }

    public Current getStatorCurrent() {
        return motors.getPrimaryMotorStatorCurrent();
    }

    public SmartRotationalMotor createRotationalMotor(GearRatio gearRatio, PidfConfig pidConfig, boolean useMotionMagicForPositionControl) {
        motors.configPid(pidConfig);

        return new SmartRotationalMotor() {
            Angle targetAngle;

            @Override
            public void setPercentageOutput(double power) {
                SmartTalonFx.this.setPercentageOutput(power);
                targetAngle = null;
            }

            @Override
            public void setToCoast() {
                motors.setNeutralMode(NeutralModeValue.Coast);
            }

            @Override
            public void setToBrake() {
                motors.setNeutralMode(NeutralModeValue.Brake);
            }

            @Override
            public Angle getAngle() {
                return fromMotorAngle(motors.getSelectedSensorPosition(), gearRatio);
            }

            @Override
            public Optional<Angle> getTargetAngle() {
                return Optional.ofNullable(targetAngle);
            }

            @Override
            public void setSensorAngle(Angle angle) {
                motors.setSelectedSensorPosition(toMotorAngle(angle, gearRatio));
            }

            @Override
            public void setTargetAngle(Angle angle) {
                setTargetAngle(angle, 0);
            }

            @Override
            public void setTargetAngle(Angle angle, double arbitraryFeedForwardPercent) {
                Angle target = toMotorAngle(angle, gearRatio);

                if (useMotionMagicForPositionControl) {
                    motors.setTargetRotation(
                        motionMagicRequest
                            .withPosition(target)
                            .withFeedForward(arbitraryFeedForwardPercent));
                }
                else {
                    motors.setTargetRotation(
                        positionRequest
                            .withPosition(target)
                            .withFeedForward(arbitraryFeedForwardPercent));
                }

                targetAngle = angle;
            }

            @Override
            public void stop() {
                motors.setPercentageOutput(new DutyCycleOut(0));
                targetAngle = null;
            }

            @Override
            public void configMotionMagic(AngularMotionConstraints motionConstraints) {
                motors.configVelocityConstraints(
                    getVelocityForConfig(motionConstraints.velocity(), gearRatio),
                    getAccelerationForConfig(motionConstraints.acceleration(), gearRatio));
            }
        };
    }

    public SmartWheeledMotor createEmpiricallyDistancedMotor(
            double revolutionsPerMetre,
            PidfConfig pidConfig,
            boolean useMotionMagicForPositionControl) {
        motors.configPid(pidConfig);

        return new SmartWheeledMotor() {
            Distance targetPosition;
            LinearVelocity targetVelocity;

            @Override
            public void setPercentageOutput(double power) {
                SmartTalonFx.this.setPercentageOutput(power);
                targetPosition = null;
                targetVelocity = null;
            }

            @Override
            public void setToCoast() {
                motors.setNeutralMode(NeutralModeValue.Coast);
            }

            @Override
            public void setToBrake() {
                motors.setNeutralMode(NeutralModeValue.Brake);
            }

            @Override
            public Distance getPosition() {
                return Units.Meters.of(motors.getSelectedSensorPosition().in(Units.Rotations) / revolutionsPerMetre);
            }

            @Override
            public void setCurrentPosition(Distance position) {
                motors.setSelectedSensorPosition(Units.Rotations.of(position.in(Units.Meters) * revolutionsPerMetre));
            }

            @Override
            public void setTargetPosition(Distance position) {
                setTargetPosition(position, 0);
            }

            @Override
            public void setTargetPosition(Distance position, double arbitraryFeedForwardPercent) {
                double target = position.in(Units.Meters) * revolutionsPerMetre;

                if (useMotionMagicForPositionControl) {
                    motors.setTargetRotation(
                        motionMagicRequest
                            .withPosition(target)
                            .withFeedForward(arbitraryFeedForwardPercent));
                }
                else {
                    motors.setTargetRotation(
                        positionRequest
                            .withPosition(target)
                            .withFeedForward(arbitraryFeedForwardPercent));
                }

                targetPosition = position;
                targetVelocity = null;
            }

            @Override
            public LinearVelocity getVelocity() {
                return Units.MetersPerSecond.of(motors.getSelectedSensorVelocity().in(Units.RotationsPerSecond) / revolutionsPerMetre);
            }

            @Override
            public void setTargetVelocity(LinearVelocity velocity) {
                motors.setTargetVelocityRps(velocityRequest.withVelocity(velocity.in(Units.MetersPerSecond) * revolutionsPerMetre));

                targetPosition = null;
                targetVelocity = velocity;
            }

            @Override
            public void stop() {
                motors.setPercentageOutput(new DutyCycleOut(0));
                targetPosition = null;
                targetVelocity = null;
            }

            @Override
            public AngularVelocity getRawVelocity() {
                return motors.getSelectedSensorVelocity();
            }

            @Override
            public Optional<Distance> getTargetPosition() {
                return Optional.ofNullable(targetPosition);
            }

            @Override
            public Optional<LinearVelocity> getTargetVelocity() {
                return Optional.ofNullable(targetVelocity);
            }
        };
    }

    public SmartWheeledMotor createWheeledMotor(
            Distance wheelDiameter,
            GearRatio gearRatio,
            PidfConfig pidConfig,
            boolean useMotionMagicForPositionControl) {
        var wheelCircumference = wheelDiameter.times(Math.PI);
        var revolutionsPerMetre = gearRatio.getReduction() / wheelCircumference.in(Units.Meters);

        return createEmpiricallyDistancedMotor(revolutionsPerMetre, pidConfig, useMotionMagicForPositionControl);
    }

    public static AngularVelocity getVelocityForConfig(AngularVelocity velocity, GearRatio motorGearRatio) {
        return toMotorAngle(Units.Rotations.of(velocity.in(Units.RotationsPerSecond)), motorGearRatio).per(Units.Second);
    }

    public static AngularAcceleration getAccelerationForConfig(AngularAcceleration acceleration, GearRatio motorGearRatio) {
        return toMotorAngle(Units.Rotations.of(acceleration.in(Units.RotationsPerSecond.per(Units.Seconds))), motorGearRatio).per(
            Units.Second).per(Units.Second);
    }

    private static Angle toMotorAngle(Angle angle, GearRatio motorGearRatio) {
        return Units.Rotations.of(motorGearRatio.getInputCountFromOutput(angle.in(Units.Rotations)));
    }

    private static Angle fromMotorAngle(Angle motorAngle, GearRatio motorGearRatio) {
        return Units.Rotations.of(motorGearRatio.getOutputCountFromInput(motorAngle.in(Units.Rotations)));
    }
}

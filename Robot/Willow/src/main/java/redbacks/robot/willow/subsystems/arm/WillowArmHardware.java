package redbacks.robot.willow.subsystems.arm;

import static redbacks.robot.willow.subsystems.arm.WillowArmConstants.*;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import arachne4.lib.scheduler.Scheduler;
import arachne4.lib.scheduler.SchedulerProvider;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import redbacks.lib.hardware.motor.SmartRotationalMotor;
import redbacks.lib.hardware.motor.ctre.SmartTalonFxBuilder;
import redbacks.lib.hardware.sensor.SmartAngleSensor;
import redbacks.lib.hardware.sensor.ctre.SmartCancoder;
import redbacks.lib.math.characteristics.MotionConstraints.AngularMotionConstraints;
import redbacks.robot.archetype.armbased.subsystems.arm.ArmIO;

public class WillowArmHardware extends ArmIO {
    public WillowArmHardware(SchedulerProvider schedulerProvider) {
        super(schedulerProvider.getScheduler());

        registerHandler(Scheduler.INITIALIZE, this::resetOffEncoders);
    }

    private final SmartRotationalMotor topMotor = SmartTalonFxBuilder
        .fromId(6, NeutralModeValue.Brake)
        .withConfig(MOTOR_CONFIG_HIGH)
        .buildUsingIndividualControl()
        .createRotationalMotor(GEAR_RATIO_HIGH, PID_CONFIG_HIGH, true);

    private final SmartRotationalMotor bottomMotor = SmartTalonFxBuilder
        .fromId(4, NeutralModeValue.Brake)
        .addMotor(new TalonFX(5), true)
        .withConfig(MOTOR_CONFIG_LOW)
        .buildUsingFollowers()
        .createRotationalMotor(GEAR_RATIO_LOW, PID_CONFIG_LOW, true);

    private final SmartCancoder lowerArmEncoder = new SmartCancoder(
        new CANcoder(4),
        WillowArmConstants.LOWER_ARM_ENCODER_OFFSET,
        true,
        Units.Degrees.of(270));

    private final SmartCancoder _upperArmEncoder = new SmartCancoder(
        new CANcoder(5),
        WillowArmConstants.UPPER_ARM_ENCODER_OFFSET,
        false,
        Units.Degrees.of(180));

    private final SmartAngleSensor upperArmEncoder = () -> Units.Radians.of(
        MathUtil.angleModulus(
            _upperArmEncoder.getAngle().in(Units.Radians) + lowerArmEncoder.getAngle().in(Units.Radians)));

    @Override
    public void updateInputs() {
        inputs.highJoint = topMotor.getAngle();
        inputs.lowJoint = bottomMotor.getAngle();
        inputs.encoderHighJoint = upperArmEncoder.getAngle();
        inputs.highJointVelocity = _upperArmEncoder.getVelocity();
        SmartDashboard.putNumber("lower encoder cancoder", lowerArmEncoder.getAngle().in(Units.Degrees));
        SmartDashboard.putNumber("upper encoder cancoder", upperArmEncoder.getAngle().in(Units.Degrees));
    }

    @Override
    public void setHighAngleTarget(Angle angle) {
        topMotor.setTargetAngle(angle);
    }

    @Override
    public void setLowAngleTarget(Angle angle) {
        bottomMotor.setTargetAngle(angle);
    }

    @Override
    public void configLowMotionMagic(AngularMotionConstraints motionConstraints) {
        bottomMotor.configMotionMagic(motionConstraints);
    }

    @Override
    public void configHighMotionMagic(AngularMotionConstraints motionConstraints) {
        topMotor.configMotionMagic(motionConstraints);
    }

    @Override
    public void resetOffEncoders() {
        bottomMotor.setSensorAngle(lowerArmEncoder.getAngle());
        topMotor.setSensorAngle(upperArmEncoder.getAngle());
    }
}

package redbacks.robot.archetype.armbased.subsystems.arm;

import arachne4.lib.Constants;
import arachne4.lib.scheduler.Scheduler;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import redbacks.lib.math.characteristics.MotionConstraints.AngularMotionConstraints;
import redbacks.lib.math.characteristics.ProfiledPidConfig;
import redbacks.lib.simulation.MotorSimConfig;
import redbacks.lib.simulation.mechanism.SmartSingleJointedArmSim;
import redbacks.lib.simulation.mechanism.SmartSingleJointedArmSim.ArmDimensions;
import redbacks.lib.simulation.mechanism.SmartSingleJointedArmSim.Characteristics;
import redbacks.robot.CommonConstants;

public class ArmSim extends ArmIO {
    private static final ArmConstants CONSTANTS = Constants.get(ArmConstants.class);

    private final SmartSingleJointedArmSim lowJointSim = new SmartSingleJointedArmSim(
        CommonConstants.LOOP_PERIOD,
        new Characteristics(
            new MotorSimConfig(DCMotor.getFalcon500(1), CONSTANTS.gearRatioLow(), 0.3),
            new ProfiledPidConfig(
                100,
                0,
                0,
                CONSTANTS.motionConstraintsForPositiveMotion().lowerArm().createTrapezoidConstraints(Units.Radians),
                null),
            new ArmDimensions(
                CONSTANTS.lowerArmLength(),
                CONSTANTS.minimumAngleLow(),
                CONSTANTS.maximumAngleLow()),
            () -> 12,
            false),
        CONSTANTS.startingPosition().lowerPivot());

    private final SmartSingleJointedArmSim highJointSim = new SmartSingleJointedArmSim(
        CommonConstants.LOOP_PERIOD,
        new Characteristics(
            new MotorSimConfig(DCMotor.getFalcon500(1), CONSTANTS.gearRatioHigh(), 0.3),
            new ProfiledPidConfig(
                100,
                0,
                0,
                CONSTANTS.motionConstraintsForPositiveMotion().upperArm().createTrapezoidConstraints(Units.Radians),
                null),
            new ArmDimensions(
                CONSTANTS.upperArmLength(),
                CONSTANTS.minimumAngleHigh(),
                CONSTANTS.maximumAngleHigh()),
            () -> 12,
            false),
        CONSTANTS.startingPosition().upperPivot());

    public ArmSim(Scheduler scheduler) {
        super(scheduler);
    }

    @Override
    public void updateInputs() {
        lowJointSim.update();
        highJointSim.update();

        inputs.highJoint = highJointSim.getCurrentAngle();
        inputs.lowJoint = lowJointSim.getCurrentAngle();
        inputs.encoderHighJoint = highJointSim.getCurrentAngle();

        inputs.highJointVelocity = highJointSim.getCurrentVelocity();
    }

    @Override
    public void setLowAngleTarget(Angle angle) {
        lowJointSim.setTargetAngle(angle);
    }

    @Override
    public void setHighAngleTarget(Angle angle) {
        highJointSim.setTargetAngle(angle);
    }

    @Override
    public void configLowMotionMagic(AngularMotionConstraints motionConstraints) {
        lowJointSim.configureMotionConstraints(motionConstraints);
    }

    @Override
    public void configHighMotionMagic(AngularMotionConstraints motionConstraints) {
        highJointSim.configureMotionConstraints(motionConstraints);
    }

    @Override
    public void resetOffEncoders() {}
}

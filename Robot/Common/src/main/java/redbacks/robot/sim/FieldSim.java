package redbacks.robot.sim;

import static arachne4.lib.math.geometry.FieldCoordinateSystem.DEFAULT_ORIGIN;
import static redbacks.field.FieldLocations.*;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.littletonrobotics.junction.Logger;
import arachne4.lib.scheduler.Scheduler;
import arachne4.lib.scheduler.SchedulerProviderBase;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import redbacks.field.FieldLocations;
import redbacks.field.Reef.Pole;
import redbacks.robot.Robot2025;
import redbacks.robot.sim.ReefSim.AlgaeStartingPosition;
import redbacks.robot.sim.ReefSim.LevelOnPole;
import redbacks.robot.sim.ReefSim.ScoringPosition;

public class FieldSim extends SchedulerProviderBase {
    private final Robot2025 robot;

    private final ReefSim reef = new ReefSim(REEF);
    private final ReefSim opponentReef = new ReefSim(OPPONENT_REEF);

    public FieldSim(Scheduler scheduler, Robot2025 robot) {
        super(scheduler);
        this.robot = robot;
    }

    {
        registerHandler(Scheduler.SIMULATION_INIT, () -> {
            for (Pole pole : Pole.values()) {
                for (LevelOnPole level : LevelOnPole.values()) {
                    if (new Random().nextInt(4) == 0) reef.scoreCoral(new ScoringPosition(pole, level));
                }
            }
            for (AlgaeStartingPosition pos : AlgaeStartingPosition.values()) {
                if (new Random().nextInt(2) == 0) reef.removeAlgae(pos);
            }
        });
        registerHandler(Scheduler.SIMULATION_EXECUTE, this::update);
    }
    private void update() {
        List<Pose3d> algae = new ArrayList<>();
        algae.addAll(reef.getStagedAlgae());
        algae.addAll(opponentReef.getStagedAlgae());

        Logger.recordOutput(
            "FieldSim/Algae",
            algae.stream()
                .map(pos -> FIELD_COORDINATE_SYSTEM.convert(pos, robot.getCoordinateConvention(), DEFAULT_ORIGIN))
                .toArray(Pose3d[]::new));

        List<Pose3d> coral = new ArrayList<>();
        coral.addAll(reef.getScoredCoral());
        coral.addAll(opponentReef.getScoredCoral());

        Logger.recordOutput(
            "FieldSim/Coral",
            coral.stream()
                .map(pos -> FIELD_COORDINATE_SYSTEM.convert(pos, robot.getCoordinateConvention(), DEFAULT_ORIGIN))
                .toArray(Pose3d[]::new));

        Logger.recordOutput(
            "FieldSim/AprilTags",
            FieldLocations.APRIL_TAGS.values()
                .stream()
                .map(
                    allianceSpecificPos -> allianceSpecificPos.in(
                        DriverStation
                            .getAlliance()
                            .orElse(Alliance.Red)))
                .map(pos -> FIELD_COORDINATE_SYSTEM.convert(pos, robot.getCoordinateConvention(), DEFAULT_ORIGIN))
                .toArray(Pose3d[]::new));

        Logger.recordOutput(
            "FieldSim/AprilTagIds",
            FieldLocations.APRIL_TAGS.keySet()
                .stream()
                .mapToInt(Integer::intValue)
                .toArray());
    }

    {
        registerHandler(Scheduler.SIMULATION_INIT, this::verifyCoords);
    }
    private void verifyCoords() {
        List<Translation2d> coords = new ArrayList<>();
        coords.add(new Translation2d(0, 0));

        // @formatter:off
        coords.add(HP_LEFT.p1);
        coords.add(HP_LEFT.midpoint);
        coords.add(HP_LEFT.midpoint.plus(HP_LEFT.unitNormal));
        coords.add(HP_LEFT.midpoint);
        coords.add(HP_LEFT.p2);

        coords.add(new Translation2d(BARGE_ZONE_MIN_X, FIELD_WIDTH.div(2)));
        coords.add(new Translation2d(BARGE_ZONE_MIN_X, BARGE_ZONE_MIN_Y));
        coords.add(new Translation2d(BARGE_ZONE_MAX_X, BARGE_ZONE_MIN_Y));
        coords.add(new Translation2d(BARGE_ZONE_MAX_X, FIELD_WIDTH.div(2)));

        coords.add(OPPONENT_PROCESSOR);
        coords.add(OPPONENT_PROCESSOR.plus(new Translation2d(0, -1)));
        coords.add(OPPONENT_PROCESSOR);

        coords.add(new Translation2d(STARTING_LINE_CENTER_X, FIELD_WIDTH.div(2)));
        coords.add(new Translation2d(STARTING_LINE_CENTER_X, FIELD_WIDTH.div(2).unaryMinus()));

        coords.add(PROCESSOR);
        coords.add(PROCESSOR.plus(new Translation2d(0, 1)));
        coords.add(PROCESSOR);

        coords.add(HP_RIGHT.p2);
        coords.add(HP_RIGHT.midpoint);
        coords.add(HP_RIGHT.midpoint.plus(HP_RIGHT.unitNormal));
        coords.add(HP_RIGHT.midpoint);
        coords.add(HP_RIGHT.p1);

        coords.add(new Translation2d(0, 0));

        coords.add(STAGING_CENTER);
        coords.add(STAGING_LEFT);
        coords.add(STAGING_RIGHT);
        coords.add(STAGING_CENTER);

        coords.add(new Translation2d(0, 0));
        // @formatter:on

        Logger.recordOutput(
            "FieldSim/Verification",
            coords.stream()
                .map(pos -> FIELD_COORDINATE_SYSTEM.convert(pos, robot.getCoordinateConvention(), DEFAULT_ORIGIN))
                .toArray(Translation2d[]::new));
    }
}

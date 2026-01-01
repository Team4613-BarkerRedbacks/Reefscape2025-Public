package redbacks.robot.sim;

import static redbacks.field.Reef.*;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
import redbacks.field.Reef;
import redbacks.field.Reef.Pole;

public class ReefSim {
    private static final Distance ALGAE_L2_HEIGHT = Reef.L2_TIP_HEIGHT.plus(Units.Inches.of(4)),
            ALGAE_L3_HEIGHT = Reef.L3_TIP_HEIGHT.plus(Units.Inches.of(4)),
            ALGAE_OFFSET_FROM_POLE_PAIR = Units.Inches.of(6);

    public static enum AlgaeStartingPosition {
        L3_AB(ALGAE_L3_HEIGHT, Pole.A, Pole.B),
        L2_CD(ALGAE_L2_HEIGHT, Pole.C, Pole.D),
        L3_EF(ALGAE_L3_HEIGHT, Pole.E, Pole.F),
        L2_GH(ALGAE_L2_HEIGHT, Pole.G, Pole.H),
        L3_IJ(ALGAE_L3_HEIGHT, Pole.I, Pole.J),
        L2_KL(ALGAE_L2_HEIGHT, Pole.K, Pole.L);

        private final Distance height;
        private final Pole leftPole, rightPole;

        AlgaeStartingPosition(Distance height, Pole leftPole, Pole rightPole) {
            this.height = height;
            this.leftPole = leftPole;
            this.rightPole = rightPole;
        }
    }

    public static enum LevelOnPole {
        L2(L2_TIP_HEIGHT.minus(Units.Inches.of(4)), Units.Inches.of(7), L2_AND_L3_PITCH.unaryMinus()),
        L3(L3_TIP_HEIGHT.minus(Units.Inches.of(4)), Units.Inches.of(7), L2_AND_L3_PITCH.unaryMinus()),
        L4(L4_TIP_HEIGHT.minus(Units.Inches.of(4.2)), POLE_CENTER_TO_L4_CENTER, Rotation2d.fromDegrees(-80));

        private final Distance height, offsetFromPoleCenter;
        private final Rotation2d pitch;

        LevelOnPole(Distance height, Distance offsetFromPoleCenter, Rotation2d pitch) {
            this.height = height;
            this.offsetFromPoleCenter = offsetFromPoleCenter;
            this.pitch = pitch;
        }
    }

    public static record ScoringPosition(Pole pole, LevelOnPole level) {}

    private final Reef reef;
    private final Set<AlgaeStartingPosition> stagedAlgae = new HashSet<>();
    private final Set<ScoringPosition> scoredCoral = new HashSet<>();

    public ReefSim(Reef reef) {
        this.reef = reef;
        reset();
    }

    public Pose3d removeAlgae(AlgaeStartingPosition pos) {
        stagedAlgae.remove(pos);
        return getAlgaePose(pos);
    }

    public Pose3d scoreCoral(ScoringPosition pos) {
        scoredCoral.add(pos);
        return getCoralPose(pos.pole, pos.level);
    }

    public void reset() {
        scoredCoral.clear();
        stagedAlgae.addAll(List.of(AlgaeStartingPosition.values()));
    }

    public List<Pose3d> getStagedAlgae() {
        return stagedAlgae.stream()
            .map(this::getAlgaePose)
            .toList();
    }

    private Pose3d getAlgaePose(AlgaeStartingPosition pos) {
        Translation2d algaeCenter = reef.getPoleCoord(pos.leftPole)
            .plus(reef.getPoleCoord(pos.rightPole))
            .div(2)
            .plus(new Translation2d(ALGAE_OFFSET_FROM_POLE_PAIR, Units.Inches.zero()).rotateBy(reef.getPoleAngle(pos.leftPole)));

        return new Pose3d(algaeCenter.getX(), algaeCenter.getY(), pos.height.in(Units.Meters), new Rotation3d());
    }

    public List<Pose3d> getScoredCoral() {
        return scoredCoral.stream()
            .map(pos -> getCoralPose(pos.pole, pos.level))
            .toList();
    }

    private Pose3d getCoralPose(Pole pole, LevelOnPole level) {
        Rotation2d poleAngle = reef.getPoleAngle(pole);
        Translation2d coralCenter = reef.getPoleCoord(pole)
            .plus(new Translation2d(level.offsetFromPoleCenter, Units.Inches.zero()).rotateBy(poleAngle));

        return new Pose3d(
            coralCenter.getX(),
            coralCenter.getY(),
            level.height.in(Units.Meters),
            new Rotation3d(0, level.pitch.getRadians(), poleAngle.getRadians()));
    }
}

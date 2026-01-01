package redbacks.field;

import java.util.Comparator;
import java.util.Map;
import java.util.function.Function;
import java.util.stream.Collectors;
import java.util.stream.Stream;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;

public class Reef {
    public static final Distance FACE_TO_FACE_DIAMETER = Units.Inches.of(65.49),
            L1_LIP_HEIGHT = Units.Inches.of(17.88),
            L2_TIP_HEIGHT = Units.Inches.of(31.72),
            L3_TIP_HEIGHT = Units.Inches.of(47.59),
            L4_TIP_HEIGHT = Units.Inches.of(71.87);

    public static final Rotation2d L2_AND_L3_PITCH = Rotation2d.fromDegrees(35);

    private static final Distance POLE_SEPARATION = Units.Inches.of(12.94),
            TUBE_DIAMETER = Units.Inches.of(1.66);

    public static final Distance POLE_CENTER_TO_L4_CENTER = Units.Inches.of(11.66).minus(TUBE_DIAMETER);

    private static final Distance CENTER_POINT_TO_POLE_PAIR_CENTER = FACE_TO_FACE_DIAMETER.div(2)
        .minus(Units.Inches.of(1.18))
        .minus(TUBE_DIAMETER.div(2))
        .minus(POLE_CENTER_TO_L4_CENTER);

    private static final Translation2d CENTER_POINT_TO_POLE_A = new Translation2d(
        CENTER_POINT_TO_POLE_PAIR_CENTER.unaryMinus(),
        POLE_SEPARATION.div(2));

    private static final Translation2d CENTER_POINT_TO_POLE_B = new Translation2d(
        CENTER_POINT_TO_POLE_PAIR_CENTER.unaryMinus(),
        POLE_SEPARATION.div(2).unaryMinus());

    private static final Translation2d CENTER_POINT_TO_ALGAE_AB = new Translation2d(
        Units.Meters.of(-0.7),
        Units.Meters.of(0));

    public static enum Algae {
        L3_AB(true, Rotation2d.kZero),
        L2_CD(false, Rotation2d.fromDegrees(60)),
        L3_EF(true, Rotation2d.fromDegrees(120)),
        L2_GH(false, Rotation2d.k180deg),
        L3_IJ(true, Rotation2d.fromDegrees(240)),
        L2_KL(false, Rotation2d.fromDegrees(300));

        private final Translation2d reefToAlgae;
        private final Rotation2d angle;
        private final boolean isL3;

        Algae(boolean isL3, Rotation2d angleFromAB) {
            this.reefToAlgae = CENTER_POINT_TO_ALGAE_AB.rotateBy(angleFromAB);
            this.angle = angleFromAB.plus(Rotation2d.k180deg);
            this.isL3 = isL3;
        }
    };

    public static enum Pole {
        A(false, Rotation2d.kZero),
        B(true, Rotation2d.kZero),
        C(false, Rotation2d.fromDegrees(60)),
        D(true, Rotation2d.fromDegrees(60)),
        E(false, Rotation2d.fromDegrees(120)),
        F(true, Rotation2d.fromDegrees(120)),
        G(false, Rotation2d.k180deg),
        H(true, Rotation2d.k180deg),
        I(false, Rotation2d.fromDegrees(240)),
        J(true, Rotation2d.fromDegrees(240)),
        K(false, Rotation2d.fromDegrees(300)),
        L(true, Rotation2d.fromDegrees(300));

        private final Translation2d reefToPole;
        private final Rotation2d angle;
        private final boolean isRHS;

        public static final Pole[] LEFT_POLES = Stream.of(Pole.values())
            .filter(pole -> !pole.isRHS)
            .toArray(Pole[]::new);

        public static final Pole[] RIGHT_POLES = Stream.of(Pole.values())
            .filter(pole -> pole.isRHS)
            .toArray(Pole[]::new);

        Pole(boolean isRHS, Rotation2d angleFromAB) {
            this.reefToPole = (isRHS ? CENTER_POINT_TO_POLE_B : CENTER_POINT_TO_POLE_A).rotateBy(angleFromAB);
            this.angle = angleFromAB.plus(Rotation2d.k180deg);
            this.isRHS = isRHS;
        }
    }

    private final Pose2d centerPoint;
    private final Map<Pole, Translation2d> poleCoords;
    private final Map<Algae, Translation2d> algaeCoords;

    public Reef(Pose2d centerPoint) {
        this.centerPoint = centerPoint;

        this.poleCoords = Stream.of(Pole.values())
            .collect(
                Collectors.toMap(
                    Function.identity(),
                    pole -> centerPoint.getTranslation().plus(pole.reefToPole.rotateBy(centerPoint.getRotation()))));

        this.algaeCoords = Stream.of(Algae.values())
            .collect(
                Collectors.toMap(
                    Function.identity(),
                    algae -> centerPoint.getTranslation().plus(algae.reefToAlgae.rotateBy(centerPoint.getRotation()))));
    }

    public Translation2d getPoleCoord(Pole pole, Distance offsetFromPoleCenter) {
        return getPoleCoord(pole)
            .plus(new Translation2d(offsetFromPoleCenter, Units.Meters.zero()).rotateBy(getPoleAngle(pole)));
    }

    public Translation2d getPoleCoord(Pole pole) {
        return poleCoords.get(pole);
    }

    public Translation2d getAlgaeCoord(Algae algae, Distance offsetFromAlgaeCenter) {
        return getAlgaeCoord(algae)
            .plus(new Translation2d(offsetFromAlgaeCenter, Units.Meters.zero()).rotateBy(algae.angle.plus(centerPoint.getRotation())));
    }

    public Translation2d getAlgaeCoord(Algae algae) {
        return algaeCoords.get(algae);
    }

    public Rotation2d getPoleAngle(Pole pole) {
        return pole.angle.plus(centerPoint.getRotation());
    }

    public Rotation2d getAlgaeAngle(Algae algae) {
        return algae.angle.plus(centerPoint.getRotation());
    }

    public Translation2d getCenter() {
        return centerPoint.getTranslation();
    }

    public boolean isAlgaeL3(Algae position) {
        return position.isL3;
    }

    public Pole getClosestPoleToPoint(Translation2d point, Pole... poles) {
        return Stream.of(poles)
            .min(Comparator.comparingDouble(pole -> getPoleCoord(pole).getDistance(point)))
            .get();
    }

    public Algae getClosestAlgaeToPoint(Translation2d point, Algae... algae) {
        return Stream.of(algae)
            .min(Comparator.comparingDouble(alga -> getAlgaeCoord(alga).getDistance(point)))
            .get();
    }

    public Pole getClosestPoleToPoint(Translation2d point) {
        return getClosestPoleToPoint(point, Pole.values());
    }

    public Algae getClosestAlgaeToPoint(Translation2d point) {
        return getClosestAlgaeToPoint(point, Algae.values());
    }
}

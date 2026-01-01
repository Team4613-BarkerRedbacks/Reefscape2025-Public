package arachne4.lib.math.geometry;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;

public class Line2d {
    public final Translation2d p1, p2, midpoint, unitNormal;
    public final Distance length;

    public Line2d(Translation2d p1, Translation2d p2, boolean normalOnRight) {
        this.p1 = p1;
        this.p2 = p2;

        this.midpoint = p1
            .plus(p2)
            .div(2);

        this.unitNormal = new Translation2d(1, 0).rotateBy(
            p2.minus(p1)
                .getAngle()
                .plus(normalOnRight ? Rotation2d.kCW_90deg : Rotation2d.kCCW_90deg));

        this.length = Units.Meters.of(p2.getDistance(p1));
    }
}

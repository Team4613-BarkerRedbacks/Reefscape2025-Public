package arachne4.lib.math;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.AngleUnit;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;

public class ArachneMath {
    public static final Distance DISTANCE_0 = Units.Meters.zero();

    public static double signedPow(double value, double exponent) {
        if (value < 0) return -Math.pow(-value, exponent);
        return Math.pow(value, exponent);
    }

    public static double getClosestEquivalentAngle(double value, double reference, AngleUnit unit) {
        double halfRotation = Units.Rotation.of(0.5).in(unit);
        return MathUtil.inputModulus(value, reference - halfRotation, reference + halfRotation);
    }

    public static Rotation2d toRotation2d(Angle angle) {
        return Rotation2d.fromRadians(angle.in(Units.Radians));
    }

    public static double sin(Angle angle) {
        return Math.sin(angle.in(Units.Radians));
    }

    public static double cos(Angle angle) {
        return Math.cos(angle.in(Units.Radians));
    }
}

package frc.robot.util;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;

public class UtilityFunctions {
    
        public static Angle rotationDifference(Rotation2d r1, Rotation2d r2) {
        double difference = r1.getRadians() - r2.getRadians();

        difference = (difference + Math.PI) % (2 * Math.PI) - Math.PI;

        while (difference < -Math.PI)
            difference += 2 * Math.PI;

        while (difference > Math.PI)
            difference -= 2 * Math.PI;

        return Units.Radians.of(Math.abs(difference));
    }
}

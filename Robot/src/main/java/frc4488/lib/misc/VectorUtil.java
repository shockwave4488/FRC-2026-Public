package frc4488.lib.misc;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.numbers.N2;

public class VectorUtil {

  public static Vector<N2> fromTranslation(Translation2d translation) {
    return VecBuilder.fill(translation.getX(), translation.getY());
  }

  public static Translation2d toTranslation(Vector<N2> vector) {
    return new Translation2d(vector.get(0), vector.get(1));
  }

  public static Vector<N2> fromRotation(Rotation2d rotation) {
    return VecBuilder.fill(rotation.getCos(), rotation.getSin());
  }

  public static Rotation2d toRotation(Vector<N2> vector) {
    return Rotation2d.fromRadians(Math.atan2(vector.get(1), vector.get(0)));
  }

  public static Vector<N2> perpendicular(Vector<N2> vector) {
    return VecBuilder.fill(vector.get(1), -vector.get(0));
  }

  public static Vector<N2> rotate(Vector<N2> vector, Rotation2d rotation) {
    double x = vector.get(0);
    double y = vector.get(1);
    return VecBuilder.fill(
        x * rotation.getCos() - y * rotation.getSin(),
        x * rotation.getSin() + y * rotation.getCos());
  }
}

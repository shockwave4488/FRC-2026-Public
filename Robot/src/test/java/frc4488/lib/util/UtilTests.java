package frc4488.lib.util;

import static org.junit.Assert.*;

import frc4488.lib.misc.Util;
import org.junit.Test;

public class UtilTests {

  @Test
  public void testSecantMethod() {
    double epsilon = 0.0001;
    assertTrue(
        Util.isInRangeWithEpsilon(
            Util.secantMethod((x) -> x * x - 2, 1, 2, epsilon), Math.sqrt(2.0), epsilon));
  }
}

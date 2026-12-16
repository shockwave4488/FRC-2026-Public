package frc4488.lib.logging;

import java.lang.annotation.ElementType;
import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;
import java.lang.annotation.Target;

/**
 * <strong>Make sure that you also include {@code _type} as a field!</strong>
 *
 * <pre>
 * <code>
 * protected String _type = getClass().getName();
 * </code>
 * </pre>
 */
@Target(ElementType.FIELD)
@Retention(RetentionPolicy.RUNTIME)
public @interface NTLevel {
  public LeveledSmartDashboard value() default LeveledSmartDashboard.HIDDEN;
}

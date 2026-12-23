package first.robot.auto;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.units.measure.Time;

public final class AutoConstants {
	public static final Time allottedAutoTime = Seconds.of(15.3);
	public static final Time disabledTime = Seconds.of(4.0);
	public static final Time overrunAnimationTime = Seconds.of(3.0);
}

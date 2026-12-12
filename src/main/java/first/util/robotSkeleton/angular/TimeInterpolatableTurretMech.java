package first.util.robotSkeleton.angular;

import org.wpilib.math.geometry.Transform3d;

public class TimeInterpolatableTurretMech extends TimeInterpolatableAngularMech {
	public TimeInterpolatableTurretMech(Transform3d base, double timeBufferSizeSecs) {
		super(base, TurretMech.axis, timeBufferSizeSecs);
	}
}

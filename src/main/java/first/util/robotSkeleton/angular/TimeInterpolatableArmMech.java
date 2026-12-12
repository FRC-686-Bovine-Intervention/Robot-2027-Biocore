package first.util.robotSkeleton.angular;

import org.wpilib.math.geometry.Transform3d;

public class TimeInterpolatableArmMech extends TimeInterpolatableAngularMech {
	public TimeInterpolatableArmMech(Transform3d base, double timeBufferSizeSecs) {
		super(base, ArmMech.axis, timeBufferSizeSecs);
	}
}

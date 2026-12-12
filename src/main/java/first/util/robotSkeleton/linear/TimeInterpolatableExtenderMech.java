package first.util.robotSkeleton.linear;

import org.wpilib.math.geometry.Transform3d;

public class TimeInterpolatableExtenderMech extends TimeInterpolatableLinearMech {
	public TimeInterpolatableExtenderMech(Transform3d base, double timeBufferSizeSecs) {
		super(base, ExtenderMech.axis, timeBufferSizeSecs);
	}
}

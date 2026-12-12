package first.util.robotSkeleton.linear;

import org.wpilib.math.geometry.Transform3d;

public class TimeInterpolatableElevatorMech extends TimeInterpolatableLinearMech {
	public TimeInterpolatableElevatorMech(Transform3d base, double timeBufferSizeSecs) {
		super(base, ElevatorMech.axis, timeBufferSizeSecs);
	}
}

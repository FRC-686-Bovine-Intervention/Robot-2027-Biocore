package first.util.robotSkeleton;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.system.Timer;

public interface Bone {
	public Transform3d getRobotRelativeTransformAtTimestamp(double timestampSecs);
	public Pose3d getFieldRelativePoseAtTimestamp(double timestampSecs);

	public default Transform3d getRobotRelativeTransform() {
		return this.getRobotRelativeTransformAtTimestamp(Timer.getTimestamp());
	}
	public default Pose3d getFieldRelativePose() {
		return this.getFieldRelativePoseAtTimestamp(Timer.getTimestamp());
	}

	public default Bone addChild(ChildBase child) {
		child.setParent(this);
		return this;
	}
}

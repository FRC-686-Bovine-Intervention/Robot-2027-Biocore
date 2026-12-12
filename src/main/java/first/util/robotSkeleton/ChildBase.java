package first.util.robotSkeleton;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

public abstract class ChildBase implements Bone {
	public final Transform3d base;

	public Bone parent;

	public ChildBase(Transform3d base) {
		this.base = base;
	}

	public ChildBase setParent(Bone parent) {
		this.parent = parent;
		return this;
	}

	@Override
	public ChildBase addChild(ChildBase child) {
		child.setParent(this);
		return this;
	}

	@Override
	public Transform3d getRobotRelativeTransformAtTimestamp(double timestampSecs) {
		return this.parent.getRobotRelativeTransform().plus(this.base);
	}

	@Override
	public Pose3d getFieldRelativePoseAtTimestamp(double timestampSecs) {
		return this.parent.getFieldRelativePose().plus(this.base);
	}
}

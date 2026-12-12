package first.util.robotSkeleton;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N3;
import org.wpilib.units.Unit;

public abstract class TimeInterpolatableMechanism3d<U extends Unit> extends Mechanism3d<U> {
	protected final TimeInterpolatableBuffer<Transform3d> transformBuffer;

	public TimeInterpolatableMechanism3d(Transform3d base, Vector<N3> axis, double timeBufferSizeSecs) {
		super(base, axis);
		this.transformBuffer = TimeInterpolatableBuffer.createBuffer(
			(start, end, t) ->
				new Transform3d(
					start.getTranslation().interpolate(end.getTranslation(), t),
					start.getRotation().interpolate(end.getRotation(), t)
				)
			,
			timeBufferSizeSecs
		);
	}

	@Override
	public Transform3d getRobotRelativeTransformAtTimestamp(double timestampSecs) {
		return this.parent
			.getRobotRelativeTransformAtTimestamp(timestampSecs)
			.plus(this.base)
			.plus(this.transformBuffer
				.getSample(timestampSecs)
				.orElse(this.transform)
			)
		;
	}

	@Override
	public Pose3d getFieldRelativePoseAtTimestamp(double timestampSecs) {
		return this.parent
			.getFieldRelativePoseAtTimestamp(timestampSecs)
			.plus(this.base)
			.plus(this.transformBuffer
				.getSample(timestampSecs)
				.orElse(this.transform)
			)
		;
	}
}

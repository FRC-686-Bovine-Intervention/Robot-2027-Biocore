package first.util.robotSkeleton.angular;

import static org.wpilib.units.Units.Radians;

import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N3;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.Measure;

import first.util.robotSkeleton.TimeInterpolatableMechanism3d;

public class TimeInterpolatableAngularMech extends TimeInterpolatableMechanism3d<AngleUnit> {
	public TimeInterpolatableAngularMech(Transform3d base, Vector<N3> axis, double timeBufferSizeSecs) {
		super(base, axis, timeBufferSizeSecs);
	}

	public void setRads(double angleRads) {
		this.transform = this.getTransformFromRads(angleRads);
	}

	public void setRadsAtTimestamp(double angleRads, double timestampSecs) {
		this.transformBuffer.addSample(timestampSecs, this.getTransformFromRads(angleRads));
	}

	public void set(Measure<AngleUnit> length) {
		this.setRads(length.in(Radians));
	}

	public void setAtTimestamp(Measure<AngleUnit> length, double timestampSecs) {
		this.setRadsAtTimestamp(length.in(Radians), timestampSecs);
	}

	public Transform3d getTransformFromRads(double angleRads) {
		return new Transform3d(
			Translation3d.ZERO,
			new Rotation3d(this.axis, angleRads)
		);
	}
}

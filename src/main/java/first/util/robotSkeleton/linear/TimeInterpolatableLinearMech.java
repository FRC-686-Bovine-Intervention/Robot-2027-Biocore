package first.util.robotSkeleton.linear;

import static org.wpilib.units.Units.Meters;

import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N3;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.Measure;

import first.util.robotSkeleton.TimeInterpolatableMechanism3d;

public class TimeInterpolatableLinearMech extends TimeInterpolatableMechanism3d<DistanceUnit> {
	public TimeInterpolatableLinearMech(Transform3d base, Vector<N3> axis, double timeBufferSizeSecs) {
		super(base, axis, timeBufferSizeSecs);
	}

	public void setMeters(double lengthMeters) {
		this.transform = this.getTransformFromMeters(lengthMeters);
	}

	public void setMetersAtTimestamp(double lengthMeters, double timestampSecs) {
		this.transformBuffer.addSample(timestampSecs, this.getTransformFromMeters(lengthMeters));
	}

	public void set(Measure<DistanceUnit> length) {
		this.setMeters(length.in(Meters));
	}

	public void setAtTimestamp(Measure<DistanceUnit> length, double timestampSecs) {
		this.setMetersAtTimestamp(length.in(Meters), timestampSecs);
	}

	public Transform3d getTransformFromMeters(double lengthMeters) {
		return new Transform3d(
			new Translation3d(this.axis.times(lengthMeters)),
			Rotation3d.ZERO
		);
	}
}

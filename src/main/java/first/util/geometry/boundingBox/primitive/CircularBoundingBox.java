package first.util.geometry.boundingBox.primitive;

import static org.wpilib.units.Units.Meters;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.Distance;

import first.util.flipping.AllianceFlipUtil;
import first.util.flipping.AllianceFlipUtil.FieldFlipType;
import first.util.geometry.boundingBox.BoundingBox;

public class CircularBoundingBox implements BoundingBox<CircularBoundingBox> {
	private final Translation2d center;
	private final double radiusMeters;

	public CircularBoundingBox(Translation2d center, double radiusMeters) {
		this.center = center;
		this.radiusMeters = radiusMeters;
	}
	public CircularBoundingBox(Translation2d center, Distance radius) {
		this(center, radius.in(Meters));
	}

	@Override
	public boolean withinBounds(double xMeters, double yMeters) {
		return Math.hypot(xMeters - this.center.getX(), yMeters - this.center.getY()) <= this.radiusMeters;
	}

	@Override
	public CircularBoundingBox flip(FieldFlipType flipType) {
		return new CircularBoundingBox(
			AllianceFlipUtil.flip(this.center, flipType),
			this.radiusMeters
		);
	}
}

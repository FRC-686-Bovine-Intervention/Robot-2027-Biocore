package first.util.geometry.boundingBox;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.Distance;

import first.util.flipping.AllianceFlippable;
import first.util.geometry.boundingBox.composite.AndBox;
import first.util.geometry.boundingBox.composite.NotBox;
import first.util.geometry.boundingBox.composite.OrBox;
import first.util.geometry.boundingBox.primitive.CircularBoundingBox;
import first.util.geometry.boundingBox.primitive.RectangularBoundingBox;

public interface BoundingBox<Self extends BoundingBox<Self>> extends AllianceFlippable<Self> {
	public boolean withinBounds(double xMeters, double yMeters);

	public default boolean withinBounds(Translation2d trans) {
		return this.withinBounds(trans.getX(), trans.getY());
	}


	public static RectangularBoundingBox rectangle(Translation2d corner1, Translation2d corner2) {
		return new RectangularBoundingBox(corner1, corner2);
	}
	public static CircularBoundingBox circle(Translation2d center, Distance radius) {
		return new CircularBoundingBox(center, radius);
	}

	public default OrBox or(BoundingBox<?>... boxes) {
		return new OrBox(this).or(boxes);
	}
	public default AndBox and(BoundingBox<?>... boxes) {
		return new AndBox(this).and(boxes);
	}
	public default NotBox not() {
		return new NotBox(this);
	}
}

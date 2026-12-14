package first.util.geometry.boundingBox.primitive;

import org.wpilib.math.geometry.Translation2d;

import first.util.flipping.AllianceFlipUtil;
import first.util.flipping.AllianceFlipUtil.FieldFlipType;
import first.util.geometry.boundingBox.BoundingBox;

public class RectangularBoundingBox implements BoundingBox<RectangularBoundingBox> {
	private final Translation2d bottomLeftCorner;
	private final Translation2d topRightCorner;

	public RectangularBoundingBox(Translation2d corner1, Translation2d corner2) {
		this.bottomLeftCorner = new Translation2d(Math.min(corner1.getX(), corner2.getX()), Math.min(corner1.getY(), corner2.getY()));
		this.topRightCorner = new Translation2d(Math.max(corner1.getX(), corner2.getX()), Math.max(corner1.getY(), corner2.getY()));
	}

	@Override
	public boolean withinBounds(double xMeters, double yMeters) {
		return
			xMeters >= this.bottomLeftCorner.getX()
			&& xMeters <= this.topRightCorner.getX()
			&& yMeters >= this.bottomLeftCorner.getY()
			&& yMeters <= this.topRightCorner.getY()
		;
	}

	@Override
	public RectangularBoundingBox flip(FieldFlipType flipType) {
		return new RectangularBoundingBox(
			AllianceFlipUtil.flip(this.bottomLeftCorner, flipType),
			AllianceFlipUtil.flip(this.topRightCorner, flipType)
		);
	}
}

package first.util.geometry.boundingBox.composite;

import org.wpilib.math.geometry.Translation2d;

import first.util.flipping.AllianceFlipUtil.FieldFlipType;
import first.util.geometry.boundingBox.BoundingBox;

public class NotBox implements BoundingBox<NotBox> {
	private final BoundingBox<?> box;

	public NotBox(BoundingBox<?> box) {
		this.box = box;
	}

	@Override
	public boolean withinBounds(double xMeters, double yMeters) {
		return !this.box.withinBounds(xMeters, yMeters);
	}
	@Override
	public boolean withinBounds(Translation2d trans) {
		return !this.box.withinBounds(trans);
	}

	@Override
	public NotBox flip(FieldFlipType flipType) {
		return new NotBox(
			this.box.flip(flipType)
		);
	}
}

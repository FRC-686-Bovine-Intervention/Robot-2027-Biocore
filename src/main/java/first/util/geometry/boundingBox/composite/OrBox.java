package first.util.geometry.boundingBox.composite;

import org.wpilib.math.geometry.Translation2d;

import first.util.flipping.AllianceFlipUtil.FieldFlipType;
import first.util.geometry.boundingBox.BoundingBox;

public class OrBox implements BoundingBox<OrBox> {
	private final BoundingBox<?>[] boxes;

	public OrBox(BoundingBox<?>... boxes) {
		this.boxes = boxes;
	}

	@Override
	public boolean withinBounds(double xMeters, double yMeters) {
		for (var box : this.boxes) {
			if (box.withinBounds(xMeters, yMeters)) {
				return true;
			}
		}
		return false;
	}
	@Override
	public boolean withinBounds(Translation2d trans) {
		for (var box : this.boxes) {
			if (box.withinBounds(trans)) {
				return true;
			}
		}
		return false;
	}

	@Override
	public OrBox or(BoundingBox<?>... boxes) {
		BoundingBox<?>[] newBoxes = new BoundingBox[this.boxes.length + boxes.length];
		System.arraycopy(this.boxes, 0, newBoxes, 0, this.boxes.length);
		System.arraycopy(boxes, 0, newBoxes, this.boxes.length, boxes.length);
		return new OrBox(newBoxes);
	}

	@Override
	public OrBox flip(FieldFlipType flipType) {
		BoundingBox<?>[] newBoxes = new BoundingBox[this.boxes.length];
		for (int i = 0; i < this.boxes.length; i++) {
			newBoxes[i] = this.boxes[i].flip(flipType);
		}
		return new OrBox(newBoxes);
	}
}

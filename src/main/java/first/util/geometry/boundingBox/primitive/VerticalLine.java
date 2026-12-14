package first.util.geometry.boundingBox.primitive;

import first.util.flipping.AllianceFlipUtil;
import first.util.flipping.AllianceFlipUtil.FieldFlipType;
import first.util.geometry.boundingBox.BoundingBox;

public class VerticalLine implements BoundingBox<VerticalLine> {
	private final double xPosMeters;
	private final int side;

	private VerticalLine(double xPosMeters, int side) {
		this.xPosMeters = xPosMeters;
		this.side = side;
	}
	public VerticalLine(double xPosMeters, boolean rightSide) {
		this(xPosMeters, (rightSide) ? (+1) : (-1));
	}

	@Override
	public boolean withinBounds(double xMeters, double yMeters) {
		return (xMeters - this.xPosMeters) * this.side >= 0.0;
	}

	@Override
	public VerticalLine flip(FieldFlipType flipType) {
		return new VerticalLine(
			AllianceFlipUtil.flipXPosMeters(this.xPosMeters, flipType),
			-this.side
		);
	}
}

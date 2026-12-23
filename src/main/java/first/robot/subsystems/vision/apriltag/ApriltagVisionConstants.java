package first.robot.subsystems.vision.apriltag;

import org.wpilib.math.geometry.Translation2d;

import first.robot.constants.FieldConstants;
import first.util.geometry.boundingBox.BoundingBox;
import first.util.geometry.boundingBox.primitive.RectangularBoundingBox;

public class ApriltagVisionConstants {
	public static final RectangularBoundingBox acceptableFieldBox = BoundingBox.rectangle(
		new Translation2d(

		),
		new Translation2d(
			FieldConstants.fieldLength,
			FieldConstants.fieldWidth
		)
	);
}

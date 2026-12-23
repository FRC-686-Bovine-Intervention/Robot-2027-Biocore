package first.robot.constants;

import static org.wpilib.units.Units.Feet;

import org.wpilib.units.measure.Distance;

public final class FieldConstants {
	public static final Distance fieldLength = Feet.of(54);
	public static final Distance fieldWidth =  Feet.of(27);

	// public static final AllianceFlipped<VerticalLine> allianceBox = AllianceFlipped.fromBlue(new VerticalLine(fieldLength.div(2.0).in(Meters), false));

	// public static final AprilTagFieldLayout apriltagLayout;
	// static {
	// 	AprilTagFieldLayout a = null;
	// 	try {
	// 		a = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark);
	// 	} catch(Exception e) {
	// 		e.printStackTrace();
	// 	}
	// 	apriltagLayout = a;
	// }
}

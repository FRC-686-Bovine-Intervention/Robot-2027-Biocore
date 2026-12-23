package first.robot.constants;

import static org.wpilib.units.Units.Feet;

import java.util.HashMap;

import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.fields.Fields;
import org.wpilib.units.measure.Distance;

public final class FieldConstants {
	public static final Field wpilibField = Fields.DEFAULT_FIELD.loadField();

	public static final Distance fieldLength = Feet.of(54.0);
	public static final Distance fieldWidth  = Feet.of(27.0);

	public static final HashMap<Integer, FieldTag> fieldAprilTags = new HashMap<>(FieldConstants.wpilibField.getTags().size());
	static {
		for (final var tag : FieldConstants.wpilibField.getTags()) {
			FieldConstants.fieldAprilTags.put(tag.getID(), tag);
		}
	}
}

package first.util.led.functions;

import org.wpilib.math.interpolation.Interpolator;
import org.wpilib.math.util.MathUtil;
import org.wpilib.util.Color;

@FunctionalInterface
public interface InterpolationFunction extends Interpolator<Color> {
	public static final InterpolationFunction step = (s, e, t) -> s;
	public static final InterpolationFunction linear = (s, e, t) -> new Color(
		MathUtil.lerp(s.red, e.red, t),
		MathUtil.lerp(s.green, e.green, t),
		MathUtil.lerp(s.blue, e.blue, t)
	);

	public default Gradient gradient(Color... colors) {
		return new Gradient(this, colors);
	}
}

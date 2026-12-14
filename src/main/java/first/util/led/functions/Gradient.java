package first.util.led.functions;

import java.util.function.DoubleFunction;
import java.util.stream.IntStream;

import org.wpilib.math.interpolation.InterpolatingTreeMap;
import org.wpilib.math.interpolation.Interpolator;
import org.wpilib.math.interpolation.InverseInterpolator;
import org.wpilib.util.Color;

public class Gradient implements DoubleFunction<Color> {
	public static final DoubleFunction<Color> blackToWhite = (double x) -> new Color(x,x,x);
	public static final DoubleFunction<Color> rainbow = new DoubleFunction<>() {
		private static final double sinusoid(double x) {
			return Math.max(Math.cos(Math.TAU * x) * (2.0 / 3.0) + (1.0 / 3.0), 0.0);
		}

		@Override
		public Color apply(double x) {
			return new Color(
				sinusoid(x - 0.0 / 3.0),
				sinusoid(x - 1.0 / 3.0),
				sinusoid(x - 2.0 / 3.0)
			);
		}
	};
	public static final DoubleFunction<Color> hueShift = (double x) -> Color.fromHSV((int)(x * 180),255,255);

	private final InterpolatingTreeMap<Double, Color> interpolator;

	public Gradient(Color color) {
		this(new InterpolatingTreeMap<>(InverseInterpolator.forDouble(), InterpolationFunction.linear));
		this.interpolator.put(0.0, color);
	}
	public Gradient(Interpolator<Color> interpolator, Color... colors) {
		this(new InterpolatingTreeMap<>(InverseInterpolator.forDouble(), interpolator));
		IntStream.range(0, colors.length).forEachOrdered((i) -> this.interpolator.put((double) i / colors.length, colors[i]));
	}
	public Gradient(InterpolatingTreeMap<Double, Color> map) {
		this.interpolator = map;
	}

	@Override
	public Color apply(double x) {
		return this.interpolator.get(x);
	}
}

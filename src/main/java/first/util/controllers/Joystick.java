package first.util.controllers;

import java.util.function.DoubleSupplier;
import java.util.function.DoubleUnaryOperator;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.event.EventLoop;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N2;
import org.wpilib.math.util.MathUtil;

import first.util.math.MathExtraUtil;

/**
 * The X and Y axes should be perpendicular to each other
 */
public class Joystick {
	private final Axis x;
	private final Axis y;

	private Joystick(Axis x, Axis y) {
		this.x = x;
		this.y = y;
	}

	public static Joystick fromAxes(Axis xAxis, Axis yAxis) {
		return new Joystick(xAxis, yAxis);
	}

	public static Joystick fromAxisSuppliers(DoubleSupplier xAxis, DoubleSupplier yAxis) {
		return Joystick.fromAxes(new Axis(xAxis), new Axis(yAxis));
	}

	public static Joystick fromAngleMagnitudeSuppliers(DoubleSupplier angleRads, DoubleSupplier magnitude) {
		return Joystick.fromAxisSuppliers(
			() -> Math.cos(angleRads.getAsDouble()) * magnitude.getAsDouble(),
			() -> Math.sin(angleRads.getAsDouble()) * magnitude.getAsDouble()
		);
	}

	public Axis x() {
		return this.x;
	}

	public Axis y() {
		return this.y;
	}

	public Vector<N2> getAsVector() {
		return VecBuilder.fill(this.x.getAsDouble(), this.y.getAsDouble());
	}

	public Joystick multiplyX(DoubleSupplier xCoef) {
		return Joystick.fromAxes(this.x.multiply(xCoef), this.y);
	}
	public Joystick multiplyX(double xCoef) {
		return Joystick.fromAxes(this.x.multiply(xCoef), this.y);
	}
	public Joystick invertX() {
		return Joystick.fromAxes(this.x.invert(), this.y);
	}

	public Joystick multiplyY(DoubleSupplier yCoef) {
		return Joystick.fromAxes(this.x, this.y.multiply(yCoef));
	}
	public Joystick multiplyY(double yCoef) {
		return Joystick.fromAxes(this.x, this.y.multiply(yCoef));
	}
	public Joystick invertY() {
		return Joystick.fromAxes(this.x, this.y.invert());
	}

	public Joystick multiply(DoubleSupplier xCoef, DoubleSupplier yCoef) {
		return Joystick.fromAxes(this.x.multiply(xCoef), this.y.multiply(yCoef));
	}
	public Joystick multiply(double xCoef, double yCoef) {
		return Joystick.fromAxes(this.x.multiply(xCoef), this.y.multiply(yCoef));
	}

	public double getMagnitude() {
		return Math.hypot(this.x.getAsDouble(), this.y.getAsDouble());
	}
	public Axis magnitude() {
		return new Axis(this::getMagnitude);
	}

	public double getRadsFromPosXCCW() {
		return Math.atan2(
			+this.y.getAsDouble(),
			+this.x.getAsDouble()
		);
	}
	public Axis radsFromPosXCCW() {
		return new Axis(this::getRadsFromPosXCCW);
	}
	public double getRadsFromPosYCCW() {
		return Math.atan2(
			-this.x.getAsDouble(),
			+this.y.getAsDouble()
		);
	}
	public Axis radsFromPosYCCW() {
		return new Axis(this::getRadsFromPosYCCW);
	}
	public double getRadsFromNegXCCW() {
		return Math.atan2(
			-this.y.getAsDouble(),
			-this.x.getAsDouble()
		);
	}
	public Axis radsFromNegXCCW() {
		return new Axis(this::getRadsFromNegXCCW);
	}
	public double getRadsFromNegYCCW() {
		return Math.atan2(
			+this.x.getAsDouble(),
			-this.y.getAsDouble()
		);
	}
	public Axis radsFromNegYCCW() {
		return new Axis(this::getRadsFromNegYCCW);
	}

	public double getRadsFromPosXCW() {
		return -this.getRadsFromPosXCCW();
	}
	public Axis radsFromPosXCW() {
		return new Axis(this::getRadsFromPosXCW);
	}
	public double getRadsFromPosYCW() {
		return -this.getRadsFromPosYCCW();
	}
	public Axis radsFromPosYCW() {
		return new Axis(this::getRadsFromPosYCW);
	}
	public double getRadsFromNegXCW() {
		return -this.getRadsFromNegXCCW();
	}
	public Axis radsFromNegXCW() {
		return new Axis(this::getRadsFromNegXCW);
	}
	public double getRadsFromNegYCW() {
		return -this.getRadsFromNegYCCW();
	}
	public Axis radsFromNegYCW() {
		return new Axis(this::getRadsFromNegYCW);
	}

	private Joystick fromMagnitudeSupplier(DoubleSupplier mag) {
		return Joystick.fromAngleMagnitudeSuppliers(this::getRadsFromPosXCCW, mag);
	}

	public Joystick roughRadialDeadband(double deadband) {
		return this.fromMagnitudeSupplier(this.magnitude().roughDeadband(deadband));
	}

	public Joystick smoothRadialDeadband(double deadband) {
		return this.fromMagnitudeSupplier(this.magnitude().smoothDeadband(deadband));
	}

	public Joystick radialSlewRateLimit(double slewRatePerSec) {
		return this.fromMagnitudeSupplier(this.magnitude().slewRateLimit(slewRatePerSec));
	}
	public Joystick radialSlewRateLimit(double positiveSlewRatePerSec, double negativeSlewRatePerSec) {
		return this.fromMagnitudeSupplier(this.magnitude().slewRateLimit(positiveSlewRatePerSec, negativeSlewRatePerSec));
	}

	public Joystick radialSensitivity(double sensitivityVal) {
		return this.fromMagnitudeSupplier(this.magnitude().sensitivity(sensitivityVal));
	}

	public Joystick individualSensitivity(double sensitivityVal) {
		final var sensFunc = Axis.sensitivityFunction(sensitivityVal);
		return Joystick.fromAxisSuppliers(
			() -> sensFunc.applyAsDouble(this.x().getAsDouble()),
			() -> sensFunc.applyAsDouble(this.y().getAsDouble())
		);
	}

	public static class Axis implements DoubleSupplier {
		private final DoubleSupplier source;

		public Axis(DoubleSupplier source) {
			this.source = source;
		}

		@Override
		public double getAsDouble() {
			return this.source.getAsDouble();
		}

		public Axis multiply(double coef) {
			return new Axis(() -> this.getAsDouble() * coef);
		}
		public Axis multiply(DoubleSupplier coef) {
			return new Axis(() -> this.getAsDouble() * coef.getAsDouble());
		}

		public Axis invert() {
			return this.multiply(-1.0);
		}

		public Axis add(double rhs) {
			return new Axis(() -> this.getAsDouble() + rhs);
		}
		public Axis add(DoubleSupplier rhs) {
			return new Axis(() -> this.getAsDouble() + rhs.getAsDouble());
		}

		public Axis roughDeadband(double deadband) {
			return new Axis(() -> MathExtraUtil.roughDeadband(this.getAsDouble(), deadband));
		}
		public Axis smoothDeadband(double deadband) {
			return new Axis(() -> MathUtil.applyDeadband(this.getAsDouble(), deadband));
		}

		public Axis slewRateLimit(double slewRatePerSec) {
			final var slewRateLimiter = new SlewRateLimiter(slewRatePerSec);
			return new Axis(() -> slewRateLimiter.calculate(this.getAsDouble()));
		}
		public Axis slewRateLimit(double positiveSlewRatePerSec, double negativeSlewRatePerSec) {
			final var slewRateLimiter = new SlewRateLimiter(positiveSlewRatePerSec, negativeSlewRatePerSec, 0.0);
			return new Axis(() -> slewRateLimiter.calculate(this.getAsDouble()));
		}

		public Axis abs() {
			return new Axis(() -> Math.abs(this.getAsDouble()));
		}

		private static DoubleUnaryOperator sensitivityFunction(double sensitivityVal) {
			return (x) -> sensitivityVal * x * x * x - sensitivityVal * x + x;
		}

		public Axis sensitivity(double sensitivityVal) {
			final var sensFunc = sensitivityFunction(sensitivityVal);
			return new Axis(() -> sensFunc.applyAsDouble(this.getAsDouble()));
		}

		public Trigger aboveThreshold(double threshold) {
			return this.aboveThreshold(threshold, Scheduler.getDefault());
		}
		public Trigger aboveThreshold(double threshold, Scheduler scheduler) {
			return this.aboveThreshold(threshold, scheduler.getDefaultEventLoop(), scheduler);
		}
		public Trigger aboveThreshold(double threshold, EventLoop loop, Scheduler scheduler) {
			return new Trigger(scheduler, loop, () -> this.getAsDouble() >= threshold);
		}
	}
}

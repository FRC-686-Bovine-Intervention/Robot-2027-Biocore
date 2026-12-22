package first.util.loggerUtil.inputs;

import java.nio.ByteBuffer;

import org.wpilib.math.util.UnitConversions;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.util.struct.Struct;
import org.wpilib.util.struct.StructSerializable;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.TalonFXS;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.util.Signal;

public class LoggedEncoder implements StructSerializable {
	private double positionRads = 0.0;
	private double velocityRadsPerSec = 0.0;

	public LoggedEncoder() {}

	private LoggedEncoder(double positionRads, double velocityRadsPerSec) {
		this.positionRads = positionRads;
		this.velocityRadsPerSec = velocityRadsPerSec;
	}

	/**
	 * @return The current position of the encoder in {@link #org.wpilib.units.Units.Radians radians}
	 */
	public double getPositionRads() {
		return this.positionRads;
	}
	/**
	 * @return The current velocity of the encoder in {@link #org.wpilib.units.Units.RadiansPerSecond radians per second}
	 */
	public double getVelocityRadsPerSec() {
		return this.velocityRadsPerSec;
	}

	public void setPositionRads(double positionRads) {
		this.positionRads = positionRads;
	}

	public void setVelocityRadsPerSec(double velocityRadsPerSec) {
		this.velocityRadsPerSec = velocityRadsPerSec;
	}

	public static record EncoderStatusSignalCache(
		StatusSignal<Angle> position,
		StatusSignal<AngularVelocity> velocity
	) {
		public static EncoderStatusSignalCache from(TalonFX talonFX) {
			return new EncoderStatusSignalCache(talonFX.getRotorPosition(), talonFX.getRotorVelocity());
		}
		public static EncoderStatusSignalCache from(TalonFXS talonFXS) {
			return new EncoderStatusSignalCache(talonFXS.getRotorPosition(), talonFXS.getRotorVelocity());
		}
		public static EncoderStatusSignalCache from(CANcoder cancoder) {
			return new EncoderStatusSignalCache(cancoder.getPosition(), cancoder.getVelocity());
		}

		public BaseStatusSignal[] getStatusSignals() {
			return new BaseStatusSignal[] {
				this.position(),
				this.velocity(),
			};
		}
	}

	public void updateFrom(EncoderStatusSignalCache statusSignals) {
		this.setPositionRads(UnitConversions.rotationsToRadians(statusSignals.position().getValueAsDouble()));
		this.setVelocityRadsPerSec(UnitConversions.rotationsToRadians(statusSignals.velocity().getValueAsDouble()));
	}

	public static record EncoderRevSignalCache(
		Signal<Double> position,
		Signal<Double> velocity
	) {
		public static EncoderRevSignalCache from(RelativeEncoder relativeEncoder) {
			return new EncoderRevSignalCache(relativeEncoder.getPosition(), relativeEncoder.getVelocity());
		}

		public static EncoderRevSignalCache from(AbsoluteEncoder absoluteEncoder) {
			return new EncoderRevSignalCache(absoluteEncoder.getPosition(), absoluteEncoder.getVelocity());
		}
	}

	public void updateFrom(EncoderRevSignalCache revSignals) {
		this.setPositionRads(UnitConversions.rotationsToRadians(revSignals.position().get()));
		this.setVelocityRadsPerSec(UnitConversions.rotationsPerMinuteToRadiansPerSecond(revSignals.velocity().get()));
	}

	public static final LoggedEncoderStruct struct = new LoggedEncoderStruct();
	public static class LoggedEncoderStruct implements Struct<LoggedEncoder> {
		@Override
		public Class<LoggedEncoder> getTypeClass() {
			return LoggedEncoder.class;
		}

		@Override
		public String getTypeName() {
			return "Encoder";
		}

		@Override
		public int getSize() {
			return Struct.DOUBLE_SIZE * 2;
		}

		@Override
		public String getSchema() {
			return "double PositionRad;double VelocityRadPerSec";
		}

		@Override
		public LoggedEncoder unpack(ByteBuffer bb) {
			var positionRads = bb.getDouble();
			var velocityRadPerSec = bb.getDouble();
			return new LoggedEncoder(positionRads, velocityRadPerSec);
		}

		@Override
		public void unpackInto(LoggedEncoder out, ByteBuffer bb) {
			out.setPositionRads(bb.getDouble());
			out.setVelocityRadsPerSec(bb.getDouble());
		}

		@Override
		public void pack(ByteBuffer bb, LoggedEncoder value) {
			bb.putDouble(value.getPositionRads());
			bb.putDouble(value.getVelocityRadsPerSec());
		}
	}
}

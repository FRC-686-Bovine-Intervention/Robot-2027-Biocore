package first.robot.subsystems.drive.modules;

import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Seconds;

import java.util.Optional;

import org.wpilib.math.util.Units;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.MotionMagicExpoVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;

import first.robot.constants.RobotConstants;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.drive.DriveConstants.ModuleConfig;
import first.robot.subsystems.drive.odometry.OdometryThread;
import first.robot.subsystems.drive.odometry.OdometryThread.DoubleBuffer;
import first.util.ExponentialProfileConstraints;
import first.util.NeutralMode;
import first.util.PIDGains;
import first.util.loggerUtil.inputs.LoggedEncodedMotor.EncodedMotorStatusSignalCache;
import first.util.loggerUtil.inputs.LoggedEncoder.EncoderStatusSignalCache;

public class ModuleIOKraken implements ModuleIO {
	// Hardware Devices
	protected final TalonFX driveMotor;
	protected final TalonFX azimuthMotor;
	protected final CANcoder azimuthEncoder;

	// Hardware Configuration
	private final TalonFXConfiguration driveMotorConfig = new TalonFXConfiguration();
	private final TalonFXConfiguration azimuthMotorConfig = new TalonFXConfiguration();
	private final CANcoderConfiguration azimuthEncoderConfig = new CANcoderConfiguration();

	// Status Signals
	private final BaseStatusSignal[] refreshSignals;
	private final BaseStatusSignal[] driveMotorConnectedSignals;
	private final BaseStatusSignal[] azimuthMotorConnectedSignals;
	private final BaseStatusSignal[] azimuthEncoderConnectedSignals;
	private final EncodedMotorStatusSignalCache driveMotorStatusSignalCache;
	private final EncodedMotorStatusSignalCache azimuthMotorStatusSignalCache;
	private final EncoderStatusSignalCache azimuthEncoderStatusSignalCache;

	// Odometry Signal Buffers
	private final DoubleBuffer drivePositionBuffer;
	private final DoubleBuffer azimuthPositionBuffer;

	// Control Requests
	private final VoltageOut driveVoltageRequest = new VoltageOut(0);
	private final VelocityVoltage driveVelocityRequest = new VelocityVoltage(0);
	private final VoltageOut azimuthVoltageRequest = new VoltageOut(0);
	private final MotionMagicExpoVoltage azimuthPositionRequest = new MotionMagicExpoVoltage(0);
	private final NeutralOut neutralOutRequest = new NeutralOut();
	private final CoastOut coastOutRequest = new CoastOut();
	private final StaticBrake staticBrakeRequest = new StaticBrake();

	public ModuleIOKraken(ModuleConfig config) {
		this.driveMotor = config.driveMotorID.talonFX();
		this.azimuthMotor = config.azimuthMotorID.talonFX();
		this.azimuthEncoder = config.azimuthMotorID.cancoder();

		this.driveMotorConfig.MotorOutput
			.withInverted(InvertedValue.CounterClockwise_Positive)
			.withNeutralMode(NeutralModeValue.Brake)
		;
		this.driveMotorConfig.ClosedLoopRamps
			.withVoltageClosedLoopRampPeriod(Seconds.of(0.075))
		;
		// this.driveConfig.OpenLoopRamps
		//     .withVoltageOpenLoopRampPeriod(Seconds.of(0.1875))
		// ;
		this.driveMotorConfig.CurrentLimits
			// .withSupplyCurrentLimit(Amps.of(70))
			// .withSupplyCurrentLowerLimit(Amps.of(70))
			// .withSupplyCurrentLowerTime(Seconds.of(0))
			.withSupplyCurrentLimitEnable(true)
			// .withStatorCurrentLimit(Amps.of(80))
			// .withStatorCurrentLimitEnable(true)
		;

		this.azimuthMotorConfig.MotorOutput
			.withInverted(config.azimuthMotorInverted)
			.withNeutralMode(NeutralModeValue.Brake)
		;
		this.azimuthMotorConfig.Feedback
			.withRemoteCANcoder(this.azimuthEncoder)
			.withRotorToSensorRatio(DriveConstants.azimuthMotorToCarriageRatio.then(DriveConstants.azimuthEncoderToCarriageRatio.inverse()).reductionUnsigned())
			.withSensorToMechanismRatio(DriveConstants.azimuthEncoderToCarriageRatio.reductionUnsigned())
		;
		this.azimuthMotorConfig.ClosedLoopGeneral
			.withContinuousWrap(true)
		;

		this.azimuthEncoder.getConfigurator().refresh(this.azimuthEncoderConfig.MagnetSensor);
		this.azimuthEncoderConfig.MagnetSensor
			.withSensorDirection(config.azimuthEncoderInverted)
			.withMagnetOffset(config.encoderZeroOffset.orElse(this.azimuthEncoderConfig.MagnetSensor.getMagnetOffsetMeasure()))
			.withAbsoluteSensorDiscontinuityPoint(Rotations.of(0.5))
		;
		this.azimuthEncoder.getConfigurator().apply(this.azimuthEncoderConfig);

		this.driveMotorStatusSignalCache = EncodedMotorStatusSignalCache.from(this.driveMotor);
		this.azimuthMotorStatusSignalCache = EncodedMotorStatusSignalCache.from(this.azimuthMotor);
		this.azimuthEncoderStatusSignalCache = EncoderStatusSignalCache.from(this.azimuthEncoder);
		this.refreshSignals = new BaseStatusSignal[] {
			this.driveMotorStatusSignalCache.encoder().position(),
			this.driveMotorStatusSignalCache.encoder().velocity(),
			this.driveMotorStatusSignalCache.motor().appliedVoltage(),
			this.driveMotorStatusSignalCache.motor().statorCurrent(),
			this.driveMotorStatusSignalCache.motor().supplyCurrent(),
			this.driveMotorStatusSignalCache.motor().torqueCurrent(),
			this.driveMotorStatusSignalCache.motor().deviceTemperature(),
			this.azimuthMotorStatusSignalCache.encoder().position(),
			this.azimuthMotorStatusSignalCache.encoder().velocity(),
			this.azimuthMotorStatusSignalCache.motor().appliedVoltage(),
			this.azimuthMotorStatusSignalCache.motor().statorCurrent(),
			this.azimuthMotorStatusSignalCache.motor().supplyCurrent(),
			this.azimuthMotorStatusSignalCache.motor().torqueCurrent(),
			this.azimuthMotorStatusSignalCache.motor().deviceTemperature(),
			this.azimuthEncoderStatusSignalCache.position(),
			this.azimuthEncoderStatusSignalCache.velocity(),
		};
		this.driveMotorConnectedSignals = new BaseStatusSignal[] {
			this.driveMotorStatusSignalCache.encoder().position(),
			this.driveMotorStatusSignalCache.encoder().velocity(),
			this.driveMotorStatusSignalCache.motor().appliedVoltage(),
			this.driveMotorStatusSignalCache.motor().statorCurrent(),
			this.driveMotorStatusSignalCache.motor().supplyCurrent(),
			this.driveMotorStatusSignalCache.motor().torqueCurrent(),
			this.driveMotorStatusSignalCache.motor().deviceTemperature(),
		};
		this.azimuthMotorConnectedSignals = new BaseStatusSignal[] {
			this.azimuthMotorStatusSignalCache.encoder().position(),
			this.azimuthMotorStatusSignalCache.encoder().velocity(),
			this.azimuthMotorStatusSignalCache.motor().appliedVoltage(),
			this.azimuthMotorStatusSignalCache.motor().statorCurrent(),
			this.azimuthMotorStatusSignalCache.motor().supplyCurrent(),
			this.azimuthMotorStatusSignalCache.motor().torqueCurrent(),
			this.azimuthMotorStatusSignalCache.motor().deviceTemperature(),
		};
		this.azimuthEncoderConnectedSignals = new BaseStatusSignal[] {
			this.azimuthEncoderStatusSignalCache.position(),
			this.azimuthEncoderStatusSignalCache.velocity(),
		};

		BaseStatusSignal.setUpdateFrequencyForAll(RobotConstants.rioUpdateFrequency, this.driveMotorStatusSignalCache.encoder().getStatusSignals());
		BaseStatusSignal.setUpdateFrequencyForAll(RobotConstants.rioUpdateFrequency.div(2), this.driveMotorStatusSignalCache.motor().getStatusSignals());
		BaseStatusSignal.setUpdateFrequencyForAll(RobotConstants.rioUpdateFrequency, this.azimuthMotorStatusSignalCache.encoder().getStatusSignals());
		BaseStatusSignal.setUpdateFrequencyForAll(RobotConstants.rioUpdateFrequency.div(2), this.azimuthMotorStatusSignalCache.motor().getStatusSignals());
		BaseStatusSignal.setUpdateFrequencyForAll(RobotConstants.rioUpdateFrequency, this.azimuthEncoderStatusSignalCache.getStatusSignals());
		BaseStatusSignal.setUpdateFrequencyForAll(DriveConstants.odometryLoopFrequency, this.driveMotorStatusSignalCache.encoder().position());
		BaseStatusSignal.setUpdateFrequencyForAll(DriveConstants.odometryLoopFrequency, this.azimuthEncoderStatusSignalCache.position());
		this.driveMotor.optimizeBusUtilization();
		this.azimuthMotor.optimizeBusUtilization();
		this.azimuthEncoder.optimizeBusUtilization();

		this.drivePositionBuffer = OdometryThread.getInstance().registerPhoenixDoubleSignal(this.driveMotorStatusSignalCache.encoder().position(), Units::rotationsToRadians);
		this.azimuthPositionBuffer = OdometryThread.getInstance().registerPhoenixDoubleSignal(this.azimuthEncoderStatusSignalCache.position(), Units::rotationsToRadians);
	}

	@Override
	public void updateInputs(ModuleIOInputs inputs) {
		BaseStatusSignal.refreshAll(this.refreshSignals);
		inputs.driveMotorConnected = BaseStatusSignal.isAllGood(this.driveMotorConnectedSignals);
		inputs.azimuthMotorConnected = BaseStatusSignal.isAllGood(this.azimuthMotorConnectedSignals);
		inputs.azimuthEncoderConnected = BaseStatusSignal.isAllGood(this.azimuthEncoderConnectedSignals);
		inputs.driveMotor.updateFrom(this.driveMotorStatusSignalCache);
		inputs.azimuthMotor.updateFrom(this.azimuthMotorStatusSignalCache);
		inputs.azimuthEncoder.updateFrom(this.azimuthEncoderStatusSignalCache);

		inputs.odometrySampleCount = this.drivePositionBuffer.getSize();
		System.arraycopy(this.drivePositionBuffer.getInternalBuffer(), 0, inputs.odometryDriveRads, 0, inputs.odometrySampleCount);
		System.arraycopy(this.azimuthPositionBuffer.getInternalBuffer(), 0, inputs.odometryAzimuthRads, 0, inputs.odometrySampleCount);
		this.drivePositionBuffer.clear();
		this.azimuthPositionBuffer.clear();
	}

	@Override
	public void setDriveVolts(double volts) {
		this.driveMotor.setControl(this.driveVoltageRequest
			.withOutput(volts)
		);
	}

	@Override
	public void setDriveVelocityRadPerSec(double velocityRadPerSec, double accelerationRadPerSecSqr, double feedforwardVolts, boolean overrideWithBrakeMode) {
		this.driveMotor.setControl(this.driveVelocityRequest
			.withVelocity(Units.radiansToRotations(velocityRadPerSec))
			.withAcceleration(Units.radiansToRotations(accelerationRadPerSecSqr))
			.withFeedForward(feedforwardVolts)
			.withOverrideBrakeDurNeutral(overrideWithBrakeMode)
		);
	}

	@Override
	public void setAzimuthVolts(double volts) {
		this.azimuthMotor.setControl(this.azimuthVoltageRequest
			.withOutput(volts)
		);
	}

	@Override
	public void setAzimuthAngleRads(double angleRads, double feedforwardVolts) {
		this.azimuthMotor.setControl(this.azimuthPositionRequest
			.withPosition(Units.radiansToRotations(angleRads))
			.withFeedForward(feedforwardVolts)
		);
	}

	@Override
	public void stopDrive(Optional<NeutralMode> neutralMode) {
		final var controlRequest = NeutralMode.selectControlRequest(neutralMode, this.neutralOutRequest, this.coastOutRequest, this.staticBrakeRequest);
		this.driveMotor.setControl(controlRequest);
	}

	@Override
	public void stopAzimuth(Optional<NeutralMode> neutralMode) {
		final var controlRequest = NeutralMode.selectControlRequest(neutralMode, this.neutralOutRequest, this.coastOutRequest, this.staticBrakeRequest);
		this.azimuthMotor.setControl(controlRequest);
	}

	@Override
	public void configDrivePID(PIDGains pidGains) {
		pidGains.update(this.driveMotorConfig.Slot0);
	}

	@Override
	public void configAzimuthPID(PIDGains pidGains) {
		pidGains.update(this.azimuthMotorConfig.Slot0);
	}

	@Override
	public void configAzimuthProfile(ExponentialProfileConstraints profileConstraints) {
		profileConstraints.update(this.azimuthMotorConfig.MotionMagic);
	}

	@Override
	public void configSendDriveMotor() {
		this.driveMotor.getConfigurator().apply(this.driveMotorConfig);
	}

	@Override
	public void configSendAzimuthMotor() {
		this.azimuthMotor.getConfigurator().apply(this.azimuthMotorConfig);
	}
}

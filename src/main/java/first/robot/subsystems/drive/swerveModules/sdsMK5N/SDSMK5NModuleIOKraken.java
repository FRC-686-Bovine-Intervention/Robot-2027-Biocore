package first.robot.subsystems.drive.swerveModules.sdsMK5N;

import static org.wpilib.units.Units.Seconds;

import java.util.Optional;

import org.wpilib.math.util.UnitConversions;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import first.robot.constants.RobotConstants;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.drive.odometry.OdometryThread;
import first.robot.subsystems.drive.odometry.OdometryThread.DoubleBuffer;
import first.robot.subsystems.drive.swerveModules.SwerveModuleIO;
import first.robot.subsystems.drive.swerveModules.sdsMK5N.SDSMK5NModuleConstants.SDSMK5NModuleConfig;
import first.util.loggerUtil.inputs.LoggedEncodedMotor.EncodedMotorStatusSignalCache;
import first.util.loggerUtil.inputs.LoggedEncoder.EncoderStatusSignalCache;
import first.util.mechanismUtil.NeutralMode;
import first.util.mechanismUtil.PIDGains;

public class SDSMK5NModuleIOKraken implements SwerveModuleIO {
	// Hardware devices
	protected final TalonFX driveMotor;
	protected final TalonFX azimuthMotor;
	protected final CANcoder azimuthEncoder;

	// Device configuration
	private final TalonFXConfiguration driveMotorConfig = new TalonFXConfiguration();
	private final TalonFXConfiguration azimuthMotorConfig = new TalonFXConfiguration();
	private final CANcoderConfiguration azimuthEncoderConfig = new CANcoderConfiguration();

	// Status Signal caches
	private final EncodedMotorStatusSignalCache driveMotorStatusSignalCache;
	private final EncodedMotorStatusSignalCache azimuthMotorStatusSignalCache;
	private final EncoderStatusSignalCache azimuthEncoderStatusSignalCache;

	// Quick reference arrays
	private final BaseStatusSignal[] refreshSignals;
	private final BaseStatusSignal[] driveMotorConnectedSignals;
	private final BaseStatusSignal[] azimuthMotorConnectedSignals;
	private final BaseStatusSignal[] azimuthEncoderConnectedSignals;

	// Odometry Buffers
	private final DoubleBuffer drivePositionBuffer;
	private final DoubleBuffer azimuthPositionBuffer;

	// Control Requests
	private final VoltageOut driveVoltageRequest = new VoltageOut(0);
	private final VelocityVoltage driveVelocityRequest = new VelocityVoltage(0);
	private final NeutralOut driveNeutralOutRequest = new NeutralOut();
	private final CoastOut driveCoastOutRequest = new CoastOut();
	private final StaticBrake driveStaticBrakeRequest = new StaticBrake();

	private final VoltageOut azimuthVoltageRequest = new VoltageOut(0);
	// private final MotionMagicVoltage azimuthPosition = new MotionMagicVoltage(0);
	private final PositionVoltage azimuthPositionRequest = new PositionVoltage(0);
	private final NeutralOut azimuthNeutralOutRequest = new NeutralOut();
	private final CoastOut azimuthCoastOutRequest = new CoastOut();
	private final StaticBrake azimuthStaticBrakeRequest = new StaticBrake();

	public SDSMK5NModuleIOKraken(SDSMK5NModuleConfig config) {
		// Construct hardware devices
		this.driveMotor = config.driveMotorID().talonFX();
		this.azimuthMotor = config.azimuthMotorID().talonFX();
		this.azimuthEncoder = config.azimuthEncoderID().cancoder();

		// Configure drive motor
		this.driveMotorConfig.MotorOutput
			.withInverted(InvertedValue.CounterClockwise_Positive)
			.withNeutralMode(NeutralModeValue.Brake)
		;
		this.driveMotorConfig.ClosedLoopRamps
			.withVoltageClosedLoopRampPeriod(Seconds.of(0.075))
		;

		this.driveMotorConfig.CurrentLimits
			.withSupplyCurrentLimitEnable(true)
		;

		// Configure azimuth motor
		this.azimuthMotorConfig.MotorOutput
			.withInverted(InvertedValue.CounterClockwise_Positive)
			.withNeutralMode(NeutralModeValue.Brake)
		;
		this.azimuthMotorConfig.CurrentLimits
			.withSupplyCurrentLimitEnable(true)
		;
		this.azimuthMotorConfig.Feedback
			.withRemoteCANcoder(this.azimuthEncoder)
			.withRotorToSensorRatio(DriveConstants.azimuthMotorToTurretRatio.then(DriveConstants.azimuthEncoderToTurretRatio.inverse()).reductionUnsigned())
			.withSensorToMechanismRatio(DriveConstants.azimuthEncoderToTurretRatio.reductionUnsigned())
		;
		this.azimuthMotorConfig.ClosedLoopGeneral
			.withContinuousWrap(true)
		;

		// Configure azimuth encoder
		this.azimuthEncoderConfig.MagnetSensor
			.withSensorDirection(SensorDirectionValue.CounterClockwise_Positive)
			.withMagnetOffset(config.encoderZeroOffset())
		;
		this.azimuthEncoder.getConfigurator().apply(this.azimuthEncoderConfig);


		// Construct status signal caches
		this.driveMotorStatusSignalCache = EncodedMotorStatusSignalCache.from(this.driveMotor);
		this.azimuthMotorStatusSignalCache = EncodedMotorStatusSignalCache.from(this.azimuthMotor);
		this.azimuthEncoderStatusSignalCache = EncoderStatusSignalCache.from(this.azimuthEncoder);

		// Construct quick reference arrays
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

		// Set update frequency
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

		// Construct odometry buffers
		this.drivePositionBuffer = OdometryThread.getInstance().registerPhoenixDoubleSignal(this.driveMotorStatusSignalCache.encoder().position(), UnitConversions::rotationsToRadians);
		this.azimuthPositionBuffer = OdometryThread.getInstance().registerPhoenixDoubleSignal(this.azimuthEncoderStatusSignalCache.position(), UnitConversions::rotationsToRadians);
	}

	@Override
	public void updateInputs(SwerveModuleIOInputs inputs) {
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
			.withVelocity(UnitConversions.radiansToRotations(velocityRadPerSec))
			.withAcceleration(UnitConversions.radiansToRotations(accelerationRadPerSecSqr))
			.withFeedForward(feedforwardVolts)
			.withOverrideBrakeDurNeutral(overrideWithBrakeMode)
		);
	}

	@Override
	public void setAzimuthVolts(double volts) {
		this.azimuthMotor.setControl(this.azimuthVoltageRequest.withOutput(volts));
	}

	@Override
	public void setAzimuthAngleRads(double angleRads, double feedforwardVolts) {
		this.azimuthMotor.setControl(this.azimuthPositionRequest
			.withPosition(UnitConversions.radiansToRotations(angleRads))
			.withFeedForward(feedforwardVolts)
		);
	}

	@Override
	public void stopDrive(Optional<NeutralMode> neutralMode) {
		this.driveMotor.setControl(NeutralMode.selectControlRequest(neutralMode, this.driveNeutralOutRequest, this.driveCoastOutRequest, this.driveStaticBrakeRequest));
	}

	@Override
	public void stopAzimuth(Optional<NeutralMode> neutralMode) {
		this.azimuthMotor.setControl(NeutralMode.selectControlRequest(neutralMode, this.azimuthNeutralOutRequest, this.azimuthCoastOutRequest, this.azimuthStaticBrakeRequest));
	}

	@Override
	public void configAzimuthPID(PIDGains pidGains) {
		pidGains.update(this.azimuthMotorConfig.Slot0);
	}

	@Override
	public void configDrivePID(PIDGains pidGains) {
		pidGains.update(this.driveMotorConfig.Slot0);
	}

	@Override
	public void configSendDrive() {
		this.driveMotor.getConfigurator().apply(this.driveMotorConfig);
	}

	@Override
	public void configSendAzimuth() {
		this.azimuthMotor.getConfigurator().apply(this.azimuthMotorConfig);
	}
}

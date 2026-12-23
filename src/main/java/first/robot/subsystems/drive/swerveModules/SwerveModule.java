package first.robot.subsystems.drive.swerveModules;

import static org.wpilib.units.Units.InchesPerSecond;
import static org.wpilib.units.Units.MetersPerSecond;

import java.util.Optional;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.util.Alert;

import first.robot.constants.RobotConstants;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.drive.DriveConstants.SwerveModuleConfig;
import first.robot.subsystems.drive.odometry.OdometryThread;
import first.util.LoggedTracer;
import first.util.loggerUtil.tunables.LoggedTunable;
import first.util.mechanismUtil.NeutralMode;
import first.util.mechanismUtil.PIDGains;

public class SwerveModule {
	private final SwerveModuleIO io;
	private final SwerveModuleIOInputsAutoLogged inputs = new SwerveModuleIOInputsAutoLogged();
	public final SwerveModuleConfig config;

	private double wheelAngularPositionRads = 0.0;
	private double wheelAngularVelocityRadsPerSec = 0.0;
	private final SwerveModulePosition modulePosition = new SwerveModulePosition();
	private final SwerveModuleVelocity moduleVelocity = new SwerveModuleVelocity();

	private final SwerveModulePosition[] modulePositionSampleBuffer = new SwerveModulePosition[OdometryThread.MAX_BUFFER_SIZE];
	private SwerveModulePosition[] modulePositionSamples = new SwerveModulePosition[0];

	private static final LoggedTunable<LinearVelocity> brakeModeThreshold = LoggedTunable.from("Subsystems/Drive/Brake Mode Threshold", InchesPerSecond::of, 1);

	private static final LoggedTunable<PIDGains> drivePIDGains = LoggedTunable.from(
		"Subsystems/Drive/Module/Drive/PID",
		new PIDGains(
			0.1,
			0.0,
			0.0
		)
	);
	private static final LoggedTunable<PIDGains> azimuthPIDGains = LoggedTunable.from(
		"Subsystems/Drive/Module/Azimuth/PID",
		new PIDGains(
			150.0,
			0.0,
			0.0
		)
	);

	// private final DeviceFaultAlerts driveMotorActiveFaultsAlert;
	// private final DeviceFaultAlerts driveMotorStickyFaultsAlert;
	// private final DeviceFaultAlerts azimuthMotorActiveFaultsAlert;
	// private final DeviceFaultAlerts azimuthMotorStickyFaultsAlert;
	// private final DeviceFaultClearer driveMotorStickyFaultClearer;
	// private final DeviceFaultClearer azimuthMotorStickyFaultClearer;

	private final Alert driveMotorDisconnectedAlert;
	private final Alert azimuthMotorDisconnectedAlert;
	private final Alert azimuthEncoderDisconnectedAlert;
	private final Alert driveMotorDisconnectedGlobalAlert;
	private final Alert azimuthMotorDisconnectedGlobalAlert;
	private final Alert azimuthEncoderDisconnectedGlobalAlert;

	public SwerveModule(SwerveModuleIO io, SwerveModuleConfig config) {
		this.io = io;
		this.config = config;

		this.io.configDrivePID(drivePIDGains.get());
		this.io.configAzimuthPID(azimuthPIDGains.get());

		for (int i = 0; i < this.modulePositionSampleBuffer.length; i++) {
			this.modulePositionSampleBuffer[i] = new SwerveModulePosition();
		}

		final var alertGroup = "Subsystems/Drive/Modules/" + this.config.name() + "/Alerts";

		// this.driveMotorActiveFaultsAlert = new DeviceFaultAlerts(new Alert(alertGroup, "Drive Motor has active faults: ", AlertType.kError));
		// this.driveMotorStickyFaultsAlert = new DeviceFaultAlerts(new Alert(alertGroup, "Drive Motor has sticky faults: ", AlertType.kWarning), FaultType.StatorCurrentLimit, FaultType.SupplyCurrentLimit);
		// this.azimuthMotorActiveFaultsAlert = new DeviceFaultAlerts(new Alert(alertGroup, "Azimuth Motor has active faults: ", AlertType.kError));
		// this.azimuthMotorStickyFaultsAlert = new DeviceFaultAlerts(new Alert(alertGroup, "Azimuth Motor has sticky faults: ", AlertType.kWarning), FaultType.StatorCurrentLimit, FaultType.SupplyCurrentLimit);
		// this.driveMotorStickyFaultClearer = new DeviceFaultClearer("Drive/Module " + this.config.name + "/Drive Motor Sticky Faults");
		// this.azimuthMotorStickyFaultClearer = new DeviceFaultClearer("Drive/Module " + this.config.name + "/Azimuth Motor Sticky Faults");

		this.driveMotorDisconnectedAlert = new Alert(alertGroup, "Drive Motor Disconnected", Alert.Level.HIGH);
		this.azimuthMotorDisconnectedAlert = new Alert(alertGroup, "Azimuth Motor Disconnected", Alert.Level.HIGH);
		this.azimuthEncoderDisconnectedAlert = new Alert(alertGroup, "Azimuth Encoder Disconnected", Alert.Level.HIGH);
		this.driveMotorDisconnectedGlobalAlert = new Alert("Module " + this.config.name() + " Drive Motor Disconnected!", Alert.Level.HIGH);
		this.azimuthMotorDisconnectedGlobalAlert = new Alert("Module " + this.config.name() + " Azimuth Motor Disconnected!", Alert.Level.HIGH);
		this.azimuthEncoderDisconnectedGlobalAlert = new Alert("Module " + this.config.name() + " Azimuth Encoder Disconnected!", Alert.Level.HIGH);

		if (!RobotConstants.tuningMode) {
			this.io.configDrivePID(drivePIDGains.get());
			this.io.configAzimuthPID(azimuthPIDGains.get());
			this.io.configSendDrive();
			this.io.configSendAzimuth();
		}

		this.periodic();
	}

	public void periodic() {
		LoggedTracer.logEpoch("CommandScheduler Periodic/VirtualSubsystem Periodic/Drive/Module Periodic/" + this.config.name() + "/Before");
		this.io.updateInputs(this.inputs);
		LoggedTracer.logEpoch("CommandScheduler Periodic/VirtualSubsystem Periodic/Drive/Module Periodic/" + this.config.name() + "/Update Inputs");
		Logger.processInputs("Inputs/Drive/Modules/" + this.config.name(), this.inputs);
		LoggedTracer.logEpoch("CommandScheduler Periodic/VirtualSubsystem Periodic/Drive/Module Periodic/" + this.config.name() + "/Process Inputs");

		this.modulePositionSamples = new SwerveModulePosition[this.inputs.odometrySampleCount];
		for (int i = 0; i < this.modulePositionSamples.length; i++) {
			final var angle = this.config.moduleTransform().getRotation().plus(
				Rotation2d.fromRadians(
					DriveConstants.azimuthEncoderToTurretRatio.applyUnsigned(this.inputs.odometryAzimuthRads[i])
				)
			);
			final var distanceMeters = DriveConstants.wheel.radiansToMeters(DriveConstants.driveMotorToWheelRatio.applyUnsigned(this.inputs.odometryDriveRads[i]));
			this.modulePositionSampleBuffer[i].distance = distanceMeters;
			this.modulePositionSampleBuffer[i].angle = angle;
		}
		System.arraycopy(this.modulePositionSampleBuffer, 0, this.modulePositionSamples, 0, this.modulePositionSamples.length);

		final var angle = this.config.moduleTransform().getRotation().plus(
			Rotation2d.fromRadians(
				DriveConstants.azimuthEncoderToTurretRatio.applyUnsigned(this.inputs.azimuthEncoder.getPositionRads())
			)
		);
		this.modulePosition.angle = angle;
		this.moduleVelocity.angle = angle;

		this.wheelAngularPositionRads = DriveConstants.driveMotorToWheelRatio.applyUnsigned(this.inputs.driveMotor.encoder.getPositionRads());
		this.wheelAngularVelocityRadsPerSec = DriveConstants.driveMotorToWheelRatio.applyUnsigned(this.inputs.driveMotor.encoder.getVelocityRadsPerSec());

		this.modulePosition.distance = DriveConstants.wheel.radiansToMeters(this.wheelAngularPositionRads);
		this.moduleVelocity.velocity = DriveConstants.wheel.radiansToMeters(this.wheelAngularVelocityRadsPerSec);

		if (drivePIDGains.hasChanged(this.hashCode())) {
			this.io.configDrivePID(drivePIDGains.get());
			this.io.configSendDrive();
		}
		if (azimuthPIDGains.hasChanged(this.hashCode())) {
			this.io.configAzimuthPID(azimuthPIDGains.get());
			this.io.configSendAzimuth();
		}

		// this.driveMotorActiveFaultsAlert.updateFrom(this.inputs.driveMotorFaults.activeFaults);
		// this.driveMotorStickyFaultsAlert.updateFrom(this.inputs.driveMotorFaults.stickyFaults);
		// this.azimuthMotorActiveFaultsAlert.updateFrom(this.inputs.azimuthMotorFaults.activeFaults);
		// this.azimuthMotorStickyFaultsAlert.updateFrom(this.inputs.azimuthMotorFaults.stickyFaults);
		// this.driveMotorStickyFaultClearer.clear(this.inputs.driveMotorFaults.stickyFaults, this.io::clearDriveStickyFaults, DeviceFaults.allMask);
		// this.azimuthMotorStickyFaultClearer.clear(this.inputs.azimuthMotorFaults.stickyFaults, this.io::clearAzimuthStickyFaults, DeviceFaults.allMask);

		this.driveMotorDisconnectedAlert.set(!this.inputs.driveMotorConnected);
		this.azimuthMotorDisconnectedAlert.set(!this.inputs.azimuthMotorConnected);
		this.azimuthEncoderDisconnectedAlert.set(!this.inputs.azimuthEncoderConnected);
		this.driveMotorDisconnectedGlobalAlert.set(!this.inputs.driveMotorConnected);
		this.azimuthMotorDisconnectedGlobalAlert.set(!this.inputs.azimuthMotorConnected);
		this.azimuthEncoderDisconnectedGlobalAlert.set(!this.inputs.azimuthEncoderConnected);

		LoggedTracer.logEpoch("CommandScheduler Periodic/VirtualSubsystem Periodic/Drive/Module Periodic/" + this.config.name() + "/Periodic");
		LoggedTracer.logEpoch("CommandScheduler Periodic/VirtualSubsystem Periodic/Drive/Module Periodic/" + this.config.name());
	}

	/**
	 * Runs the module with the specified setpoint state. Must be called
	 * periodically.
	 */
	public void runSetpoint(SwerveModuleVelocity setpoint) {
		final var optimizedSetpoint = setpoint.optimize(this.getAngle());

		final var turnSetpoint = optimizedSetpoint.angle;
		this.io.setAzimuthAngleRads(turnSetpoint.minus(this.config.moduleTransform().getRotation()).getRadians(), 0.0);

		optimizedSetpoint.velocity *= turnSetpoint.minus(this.getAngle()).getCos();

		final var velocityRadPerSec = DriveConstants.driveMotorToWheelRatio.inverse().applyUnsigned(DriveConstants.wheel.metersToRadians(optimizedSetpoint.velocity));

		final var belowBrakeModeThreshold = Math.abs(optimizedSetpoint.velocity) < brakeModeThreshold.get().in(MetersPerSecond);

		// new Alert("TEMP NORMAL DRIVE CONST FF", AlertType.kError).set(true);
		this.io.setDriveVelocityRadPerSec(velocityRadPerSec, 0.0, optimizedSetpoint.velocity * 2.2, belowBrakeModeThreshold);
	}

	// public void runSetpoint(double vXMetersPerSecond, double vYMetersPerSecond, double aXMetersPerSecondSqr, double aYMetersPerSecondSqr, double ffXVolts, double ffYVolts) {
	// 	var currentModuleAngle = this.getAngle();
	// 	var veloMagnitudeMPS = Math.hypot(vXMetersPerSecond, vYMetersPerSecond);
	// 	var accelMagnitudeMPSS = Math.hypot(aXMetersPerSecondSqr, aYMetersPerSecondSqr);
	// 	var feedforwardMagnitudeVolts = Math.hypot(ffXVolts, ffYVolts);
	// 	double targetModuleAngleX;
	// 	double targetModuleAngleY;
	// 	if (veloMagnitudeMPS > 0.0) {
	// 		targetModuleAngleX = vXMetersPerSecond / veloMagnitudeMPS;
	// 		targetModuleAngleY = vYMetersPerSecond / veloMagnitudeMPS;
	// 	} else if (feedforwardMagnitudeVolts > 0.0) {
	// 		targetModuleAngleX = ffXVolts / feedforwardMagnitudeVolts;
	// 		targetModuleAngleY = ffYVolts / feedforwardMagnitudeVolts;
	// 	} else {
	// 		targetModuleAngleX = currentModuleAngle.getCos();
	// 		targetModuleAngleY = currentModuleAngle.getSin();
	// 	}
	// 	// Optimize target angle
	// 	if (targetModuleAngleX * currentModuleAngle.getCos() + targetModuleAngleY * currentModuleAngle.getSin() < 0.0) {
	// 		targetModuleAngleX *= -1.0;
	// 		targetModuleAngleY *= -1.0;
	// 	}

	// 	var driveVeloMPS = vXMetersPerSecond * currentModuleAngle.getCos() + vYMetersPerSecond * currentModuleAngle.getSin();
	// 	var driveAccelMPSS = aXMetersPerSecondSqr * currentModuleAngle.getCos() + aYMetersPerSecondSqr * currentModuleAngle.getSin();
	// 	var driveFFVolts = ffXVolts * currentModuleAngle.getCos() + ffYVolts * currentModuleAngle.getSin();

	// 	var driveVeloRadPerSec = DriveConstants.driveMotorToWheelRatio.inverse().applyUnsigned(DriveConstants.wheel.metersToRadians(driveVeloMPS));
	// 	var driveAccelRadPerSecSqr = DriveConstants.driveMotorToWheelRatio.inverse().applyUnsigned(DriveConstants.wheel.metersToRadians(driveAccelMPSS));

	// 	var belowBrakeModeThreshold = veloMagnitudeMPS < brakeModeThreshold.get().in(MetersPerSecond);

	// 	var targetAzimuthAngleX = targetModuleAngleX * +this.config.moduleTransform.getRotation().getCos() + targetModuleAngleY * +this.config.moduleTransform.getRotation().getSin();
	// 	var targetAzimuthAngleY = targetModuleAngleX * -this.config.moduleTransform.getRotation().getSin() + targetModuleAngleY * +this.config.moduleTransform.getRotation().getCos();

	// 	this.io.setAzimuthAngleRads(Math.atan2(targetAzimuthAngleY, targetAzimuthAngleX), 0.0);
	// 	this.io.setDriveVelocityRadPerSec(driveVeloRadPerSec, driveAccelRadPerSecSqr, driveFFVolts, belowBrakeModeThreshold);

	// 	Logger.recordOutput("Drive/Module/" + this.config.name + "/Target Angle", Rotation2d.fromRadians(Math.atan2(targetModuleAngleY, targetModuleAngleX)));
	// 	Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive Velo MPS", driveVeloMPS, MetersPerSecond);
	// 	Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive Velo RadPerSec", driveVeloRadPerSec, RadiansPerSecond);
	// 	Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive Accel MPSS", driveAccelMPSS, MetersPerSecondPerSecond);
	// 	Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive Accel RadPerSecSqr", driveAccelRadPerSecSqr, RadiansPerSecondPerSecond);
	// 	Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive FF Volts", driveFFVolts, Volts);
	// 	Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive FFX Volts", ffXVolts, Volts);
	// 	Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive FFY Volts", ffYVolts, Volts);
	// 	Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive FF angle", new Rotation2d(ffXVolts, ffYVolts));
	// 	Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive Azimuth angle", new Rotation2d(targetAzimuthAngleX, targetAzimuthAngleY));

	// 	this.driveVelo = new SwerveModuleState(
	// 		veloMagnitudeMPS,
	// 		new Rotation2d(vXMetersPerSecond, vYMetersPerSecond)
	// 	);
	// 	this.driveAccel = new SwerveModuleState(
	// 		accelMagnitudeMPSS,
	// 		new Rotation2d(aXMetersPerSecondSqr, aYMetersPerSecondSqr)
	// 	);
	// 	this.driveFF = new SwerveModuleState(
	// 		feedforwardMagnitudeVolts,
	// 		new Rotation2d(ffXVolts, ffYVolts)
	// 	);
	// 	this.driveScaledVelo = new SwerveModuleState(
	// 		driveVeloMPS,
	// 		new Rotation2d(vXMetersPerSecond, vYMetersPerSecond)
	// 	);
	// 	this.driveScaledAccel = new SwerveModuleState(
	// 		driveAccelRadPerSecSqr,
	// 		new Rotation2d(aXMetersPerSecondSqr, aYMetersPerSecondSqr)
	// 	);
	// 	this.driveScaledFF = new SwerveModuleState(
	// 		driveFFVolts,
	// 		new Rotation2d(ffXVolts, ffYVolts)
	// 	);
	// }

	public SwerveModuleVelocity driveVelo = new SwerveModuleVelocity();
	public SwerveModuleVelocity driveAccel = new SwerveModuleVelocity();
	public SwerveModuleVelocity driveFF = new SwerveModuleVelocity();
	public SwerveModuleVelocity driveScaledVelo = new SwerveModuleVelocity();
	public SwerveModuleVelocity driveScaledAccel = new SwerveModuleVelocity();
	public SwerveModuleVelocity driveScaledFF = new SwerveModuleVelocity();

	/**
	 * Runs the module with the specified voltage
	 * Must be called periodically.
	 */
	public void runVolts(double volts, Rotation2d moduleAngle) {
		this.io.setAzimuthAngleRads(moduleAngle.minus(this.config.moduleTransform().getRotation()).getRadians(), 0.0);
		this.io.setDriveVolts(volts);
	}

	public void runDriveVolts(double volts) {
		this.io.setDriveVolts(volts);
	}
	public void runAzimuthVolts(double volts) {
		this.io.setAzimuthVolts(volts);
	}

	public void stopDrive(Optional<NeutralMode> neutralMode) {
		this.io.stopDrive(neutralMode);
	}
	public void stopTurn(Optional<NeutralMode> neutralMode) {
		this.io.stopAzimuth(neutralMode);
	}

	public SwerveModulePosition getModulePosition() {
		return this.modulePosition;
	}
	public SwerveModulePosition[] getModulePositionSamples() {
		return this.modulePositionSamples;
	}
	/** Returns the module state (turn angle and drive velocity). */
	public SwerveModuleVelocity getModuleState() {
		return this.moduleVelocity;
	}

	/** Returns the current turn angle of the module. */
	public Rotation2d getAngle() {
		return this.getModulePosition().angle;
	}

	/** Returns the current drive position of the module in radians. */
	public double getWheelAngularPositionRads() {
		return this.wheelAngularPositionRads;
	}
	/** Returns the drive velocity in radians/sec. */
	public double getWheelAngularVelocityRadsPerSec() {
		return this.wheelAngularVelocityRadsPerSec;
	}
	/** Returns the current drive position of the module in radians. */
	public double getWheelLinearPositionMeters() {
		return this.getModulePosition().distance;
	}
	/** Returns the drive velocity in radians/sec. */
	public double getWheelLinearVelocityMetersPerSec() {
		return this.getModuleState().velocity;
	}

	public double getDriveAppliedVolts()        {return this.inputs.driveMotor.motor.getAppliedVolts();}
	public double getDriveStatorCurrentAmps()   {return this.inputs.driveMotor.motor.getStatorCurrentAmps();}
	public double getDriveSupplyCurrentAmps()   {return this.inputs.driveMotor.motor.getSupplyCurrentAmps();}
	public double getDriveTorqueCurrentAmps()   {return this.inputs.driveMotor.motor.getTorqueCurrentAmps();}
	public double getDriveTempCelsius()         {return this.inputs.driveMotor.motor.getDeviceTempCel();}

	public double getAzimuthAppliedVolts()      {return this.inputs.azimuthMotor.motor.getAppliedVolts();}
	public double getAzimuthStatorCurrentAmps() {return this.inputs.azimuthMotor.motor.getStatorCurrentAmps();}
	public double getAzimuthSupplyCurrentAmps() {return this.inputs.azimuthMotor.motor.getSupplyCurrentAmps();}
	public double getAzimuthTorqueCurrentAmps() {return this.inputs.azimuthMotor.motor.getTorqueCurrentAmps();}
	public double getAzimuthTempCelsius()       {return this.inputs.azimuthMotor.motor.getDeviceTempCel();}

	public double getAzimuthMotorTurretPositionRads()       {return DriveConstants.azimuthMotorToTurretRatio.applyUnsigned(this.inputs.azimuthMotor.encoder.getPositionRads());}
	public double getAzimuthMotorTurretVelocityRadsPerSec() {return DriveConstants.azimuthMotorToTurretRatio.applyUnsigned(this.inputs.azimuthMotor.encoder.getVelocityRadsPerSec());}
}

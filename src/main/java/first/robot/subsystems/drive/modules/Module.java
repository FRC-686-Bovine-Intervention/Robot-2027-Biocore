package first.robot.subsystems.drive.modules;

import static org.wpilib.units.Units.InchesPerSecond;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;
import static org.wpilib.units.Units.Volts;

import java.util.Optional;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.util.Alert;

import first.robot.constants.RobotConstants;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.drive.DriveConstants.ModuleConfig;
import first.robot.subsystems.drive.odometry.OdometryThread;
import first.util.ExponentialProfileConstraints;
import first.util.LoggedTracer;
import first.util.loggerUtil.tunables.LoggedTunable;
import first.util.mechanismUtil.NeutralMode;
import first.util.mechanismUtil.PIDGains;

public class Module {
	private final ModuleIO io;
	private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
	public final ModuleConfig config;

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
			5.0,
			0.0,
			0.0
		)
	);
	private static final LoggedTunable<ExponentialProfileConstraints> azimuthProfileConstraints = LoggedTunable.from(
		"Subsystems/Drive/Module/Azimuth/Profile",
		new ExponentialProfileConstraints(
			5.0,
			0.0,
			12.0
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

	public Module(ModuleIO io, ModuleConfig config) {
		this.io = io;
		this.config = config;

		this.io.configDrivePID(drivePIDGains.get());
		this.io.configAzimuthPID(azimuthPIDGains.get());

		for (int i = 0; i < this.modulePositionSampleBuffer.length; i++) {
			this.modulePositionSampleBuffer[i] = new SwerveModulePosition();
		}

		final var alertGroup = "Subsystems/Drive/Modules/" + this.config.name + "/Alerts";

		this.driveMotorDisconnectedAlert = new Alert(alertGroup, "Drive Motor Disconnected", Alert.Level.HIGH);
		this.azimuthMotorDisconnectedAlert = new Alert(alertGroup, "Azimuth Motor Disconnected", Alert.Level.HIGH);
		this.azimuthEncoderDisconnectedAlert = new Alert(alertGroup, "Azimuth Encoder Disconnected", Alert.Level.HIGH);
		this.driveMotorDisconnectedGlobalAlert = new Alert("Module " + this.config.name + " Drive Motor Disconnected!", Alert.Level.HIGH);
		this.azimuthMotorDisconnectedGlobalAlert = new Alert("Module " + this.config.name + " Azimuth Motor Disconnected!", Alert.Level.HIGH);
		this.azimuthEncoderDisconnectedGlobalAlert = new Alert("Module " + this.config.name + " Azimuth Encoder Disconnected!", Alert.Level.HIGH);

		if (!RobotConstants.tuningMode) {
			this.io.configDrivePID(drivePIDGains.get());
			this.io.configAzimuthPID(azimuthPIDGains.get());
			this.io.configSendDriveMotor();
			this.io.configSendAzimuthMotor();
		}

		this.periodic();
	}

	public void periodic() {
		LoggedTracer.logEpoch("Scheduler Periodic/VirtualSubsystem Periodic/Drive/Module Periodic/" + this.config.name + "/Before");
		this.io.updateInputs(this.inputs);
		LoggedTracer.logEpoch("Scheduler Periodic/VirtualSubsystem Periodic/Drive/Module Periodic/" + this.config.name + "/Update Inputs");
		Logger.processInputs("Inputs/Drive/Modules/" + this.config.name, this.inputs);
		LoggedTracer.logEpoch("Scheduler Periodic/VirtualSubsystem Periodic/Drive/Module Periodic/" + this.config.name + "/Process Inputs");

		this.modulePositionSamples = new SwerveModulePosition[this.inputs.odometrySampleCount];
		for (int i = 0; i < this.modulePositionSamples.length; i++) {
			final var angle = this.config.moduleTransform.getRotation().plus(
				Rotation2d.fromRadians(
					DriveConstants.azimuthEncoderToCarriageRatio.applyUnsigned(this.inputs.odometryAzimuthRads[i])
				)
			);
			final var distanceMeters = DriveConstants.wheel.radiansToMeters(DriveConstants.driveMotorToWheelRatio.applyUnsigned(this.inputs.odometryDriveRads[i]));
			this.modulePositionSampleBuffer[i].distance = distanceMeters;
			this.modulePositionSampleBuffer[i].angle = angle;
		}
		System.arraycopy(this.modulePositionSampleBuffer, 0, this.modulePositionSamples, 0, this.modulePositionSamples.length);

		final var angle = this.config.moduleTransform.getRotation().plus(
			Rotation2d.fromRadians(
				DriveConstants.azimuthEncoderToCarriageRatio.applyUnsigned(this.inputs.azimuthEncoder.getPositionRads())
			)
		);
		this.modulePosition.angle = angle;
		this.moduleVelocity.angle = angle;

		this.wheelAngularPositionRads = DriveConstants.driveMotorToWheelRatio.applyUnsigned(this.inputs.driveMotor.encoder.getPositionRads());
		this.wheelAngularVelocityRadsPerSec = DriveConstants.driveMotorToWheelRatio.applyUnsigned(this.inputs.driveMotor.encoder.getVelocityRadsPerSec());

		this.modulePosition.distanceMeters = DriveConstants.wheel.radiansToMeters(this.wheelAngularPositionRads);
		this.moduleVelocity.velocity = DriveConstants.wheel.radiansToMeters(this.wheelAngularVelocityRadsPerSec);

		if (Module.drivePIDGains.hasChanged(this.hashCode())) {
			this.io.configDrivePID(Module.drivePIDGains.get());
			this.io.configSendDriveMotor();
		}
		if (
			Module.azimuthPIDGains.hasChanged(this.hashCode())
			| Module.azimuthProfileConstraints.hasChanged(this.hashCode())
		) {
			this.io.configAzimuthPID(Module.azimuthPIDGains.get());
			this.io.configAzimuthProfile(Module.azimuthProfileConstraints.get());
			this.io.configSendAzimuthMotor();
		}

		this.driveMotorDisconnectedAlert.set(!this.inputs.driveMotorConnected);
		this.azimuthMotorDisconnectedAlert.set(!this.inputs.azimuthMotorConnected);
		this.azimuthEncoderDisconnectedAlert.set(!this.inputs.azimuthEncoderConnected);
		this.driveMotorDisconnectedGlobalAlert.set(!this.inputs.driveMotorConnected);
		this.azimuthMotorDisconnectedGlobalAlert.set(!this.inputs.azimuthMotorConnected);
		this.azimuthEncoderDisconnectedGlobalAlert.set(!this.inputs.azimuthEncoderConnected);

		LoggedTracer.logEpoch("Scheduler Periodic/VirtualSubsystem Periodic/Drive/Module Periodic/" + this.config.name + "/Periodic");
		LoggedTracer.logEpoch("Scheduler Periodic/VirtualSubsystem Periodic/Drive/Module Periodic/" + this.config.name);
	}

	/**
	 * Runs the module with the specified setpoint state. Must be called
	 * periodically.
	 */
	public void runSetpoint(SwerveModuleVelocity setpoint) {
		setpoint.optimize(this.getAngle());

		var turnSetpoint = setpoint.angle;
		this.io.setAzimuthAngleRads(turnSetpoint.minus(this.config.moduleTransform.getRotation()).getRadians(), 0.0);

		setpoint.velocity *= turnSetpoint.minus(this.getAngle()).getCos();

		var velocityRadPerSec = DriveConstants.driveMotorToWheelRatio.inverse().applyUnsigned(DriveConstants.wheel.metersToRadians(setpoint.velocity));

		var belowBrakeModeThreshold = Math.abs(setpoint.velocity) < brakeModeThreshold.get().in(MetersPerSecond);

		// new Alert("TEMP NORMAL DRIVE CONST FF", Alert.Level.HIGH).set(true);
		this.io.setDriveVelocityRadPerSec(velocityRadPerSec, 0.0, setpoint.velocity * 2.2, belowBrakeModeThreshold);
	}

	public void runSetpoint(double vXMetersPerSecond, double vYMetersPerSecond, double aXMetersPerSecondSqr, double aYMetersPerSecondSqr, double ffXVolts, double ffYVolts) {
		var currentModuleAngle = this.getAngle();
		var veloMagnitudeMPS = Math.hypot(vXMetersPerSecond, vYMetersPerSecond);
		var accelMagnitudeMPSS = Math.hypot(aXMetersPerSecondSqr, aYMetersPerSecondSqr);
		var feedforwardMagnitudeVolts = Math.hypot(ffXVolts, ffYVolts);
		double targetModuleAngleX;
		double targetModuleAngleY;
		if (veloMagnitudeMPS > 0.0) {
			targetModuleAngleX = vXMetersPerSecond / veloMagnitudeMPS;
			targetModuleAngleY = vYMetersPerSecond / veloMagnitudeMPS;
		} else if (feedforwardMagnitudeVolts > 0.0) {
			targetModuleAngleX = ffXVolts / feedforwardMagnitudeVolts;
			targetModuleAngleY = ffYVolts / feedforwardMagnitudeVolts;
		} else {
			targetModuleAngleX = currentModuleAngle.getCos();
			targetModuleAngleY = currentModuleAngle.getSin();
		}
		// Optimize target angle
		if (targetModuleAngleX * currentModuleAngle.getCos() + targetModuleAngleY * currentModuleAngle.getSin() < 0.0) {
			targetModuleAngleX *= -1.0;
			targetModuleAngleY *= -1.0;
		}

		var driveVeloMPS = vXMetersPerSecond * currentModuleAngle.getCos() + vYMetersPerSecond * currentModuleAngle.getSin();
		var driveAccelMPSS = aXMetersPerSecondSqr * currentModuleAngle.getCos() + aYMetersPerSecondSqr * currentModuleAngle.getSin();
		var driveFFVolts = ffXVolts * currentModuleAngle.getCos() + ffYVolts * currentModuleAngle.getSin();

		var driveVeloRadPerSec = DriveConstants.driveMotorToWheelRatio.inverse().applyUnsigned(DriveConstants.wheel.metersToRadians(driveVeloMPS));
		var driveAccelRadPerSecSqr = DriveConstants.driveMotorToWheelRatio.inverse().applyUnsigned(DriveConstants.wheel.metersToRadians(driveAccelMPSS));

		var belowBrakeModeThreshold = veloMagnitudeMPS < brakeModeThreshold.get().in(MetersPerSecond);

		var targetAzimuthAngleX = targetModuleAngleX * +this.config.moduleTransform.getRotation().getCos() + targetModuleAngleY * +this.config.moduleTransform.getRotation().getSin();
		var targetAzimuthAngleY = targetModuleAngleX * -this.config.moduleTransform.getRotation().getSin() + targetModuleAngleY * +this.config.moduleTransform.getRotation().getCos();

		this.io.setAzimuthAngleRads(Math.atan2(targetAzimuthAngleY, targetAzimuthAngleX), 0.0);
		this.io.setDriveVelocityRadPerSec(driveVeloRadPerSec, driveAccelRadPerSecSqr, driveFFVolts, belowBrakeModeThreshold);

		Logger.recordOutput("Drive/Module/" + this.config.name + "/Target Angle", Rotation2d.fromRadians(Math.atan2(targetModuleAngleY, targetModuleAngleX)));
		Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive Velo MPS", driveVeloMPS, MetersPerSecond);
		Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive Velo RadPerSec", driveVeloRadPerSec, RadiansPerSecond);
		Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive Accel MPSS", driveAccelMPSS, MetersPerSecondPerSecond);
		Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive Accel RadPerSecSqr", driveAccelRadPerSecSqr, RadiansPerSecondPerSecond);
		Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive FF Volts", driveFFVolts, Volts);
		Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive FFX Volts", ffXVolts, Volts);
		Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive FFY Volts", ffYVolts, Volts);
		Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive FF angle", new Rotation2d(ffXVolts, ffYVolts));
		Logger.recordOutput("Drive/Module/" + this.config.name + "/Drive Azimuth angle", new Rotation2d(targetAzimuthAngleX, targetAzimuthAngleY));

		this.driveVelo = new SwerveModuleVelocity(
			veloMagnitudeMPS,
			new Rotation2d(vXMetersPerSecond, vYMetersPerSecond)
		);
		this.driveAccel = new SwerveModuleVelocity(
			accelMagnitudeMPSS,
			new Rotation2d(aXMetersPerSecondSqr, aYMetersPerSecondSqr)
		);
		this.driveFF = new SwerveModuleVelocity(
			feedforwardMagnitudeVolts,
			new Rotation2d(ffXVolts, ffYVolts)
		);
		this.driveScaledVelo = new SwerveModuleVelocity(
			driveVeloMPS,
			new Rotation2d(vXMetersPerSecond, vYMetersPerSecond)
		);
		this.driveScaledAccel = new SwerveModuleVelocity(
			driveAccelRadPerSecSqr,
			new Rotation2d(aXMetersPerSecondSqr, aYMetersPerSecondSqr)
		);
		this.driveScaledFF = new SwerveModuleVelocity(
			driveFFVolts,
			new Rotation2d(ffXVolts, ffYVolts)
		);
	}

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
		this.io.setAzimuthAngleRads(moduleAngle.minus(this.config.moduleTransform.getRotation()).getRadians(), 0.0);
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
	public SwerveModuleVelocity getModuleVelocity() {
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
		return this.getModuleVelocity().velocity;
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

	public double getAzimuthMotorCarriagePositionRads()       {return DriveConstants.azimuthMotorToCarriageRatio.applyUnsigned(this.inputs.azimuthMotor.encoder.getPositionRads());}
	public double getAzimuthMotorCarriageVelocityRadsPerSec() {return DriveConstants.azimuthMotorToCarriageRatio.applyUnsigned(this.inputs.azimuthMotor.encoder.getVelocityRadsPerSec());}
}

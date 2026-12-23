package first.robot.subsystems.drive.swerveModules;

import java.util.Optional;

import org.littletonrobotics.junction.AutoLog;

import first.robot.subsystems.drive.odometry.OdometryThread;
import first.util.loggerUtil.inputs.LoggedEncodedMotor;
import first.util.loggerUtil.inputs.LoggedEncoder;
import first.util.mechanismUtil.NeutralMode;
import first.util.mechanismUtil.PIDGains;

public interface SwerveModuleIO {
	@AutoLog
	public static class SwerveModuleIOInputs {
		public boolean driveMotorConnected = false;
		public boolean azimuthMotorConnected = false;
		public boolean azimuthEncoderConnected = false;
		public LoggedEncodedMotor driveMotor = new LoggedEncodedMotor();
		public LoggedEncodedMotor azimuthMotor = new LoggedEncodedMotor();
		public LoggedEncoder azimuthEncoder = new LoggedEncoder();

		public int odometrySampleCount = 0;
		public double[] odometryDriveRads = new double[OdometryThread.MAX_BUFFER_SIZE];
		public double[] odometryAzimuthRads = new double[OdometryThread.MAX_BUFFER_SIZE];
	}

	/** Updates the set of loggable inputs. */
	public default void updateInputs(SwerveModuleIOInputs inputs) {}

	/** Run the drive motor at the specified voltage. */
	public default void setDriveVolts(double volts) {}
	public default void setDriveVelocityRadPerSec(double velocityRadPerSec, double accelerationRadPerSecSqr, double feedforwardVolts, boolean overrideWithBrakeMode) {}

	/** Run the turn motor at the specified voltage. */
	public default void setAzimuthVolts(double volts) {}
	public default void setAzimuthAngleRads(double angleRads, double feedforwardVolts) {}

	public default void stopDrive(Optional<NeutralMode> neutralMode) {}
	public default void stopAzimuth(Optional<NeutralMode> neutralMode) {}

	public default void configDrivePID(PIDGains pidGains) {}
	public default void configAzimuthPID(PIDGains pidGains) {}

	public default void configSendDrive() {}
	public default void configSendAzimuth() {}
}

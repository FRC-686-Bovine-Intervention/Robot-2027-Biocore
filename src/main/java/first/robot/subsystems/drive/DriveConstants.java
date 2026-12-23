package first.robot.subsystems.drive;

import static org.wpilib.units.Units.Hertz;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;

import java.util.Arrays;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Frequency;
import org.wpilib.units.measure.LinearVelocity;

import first.robot.constants.HardwareDevices;
import first.robot.subsystems.drive.swerveModules.sdsMK5N.SDSMK5NModuleConstants;
import first.robot.subsystems.drive.swerveModules.sdsMK5N.SDSMK5NModuleConstants.SDSMK5NModuleConfig;
import first.util.mechanismUtil.GearRatio;
import first.util.mechanismUtil.LinearRelation;

public final class DriveConstants {
	public static final double odometryLoopFrequencyHz = 250.0;
	public static final Frequency odometryLoopFrequency = Hertz.of(odometryLoopFrequencyHz);

	/**Distance between the front and back wheels*/
	public static final Distance trackWidthX = Inches.of(25.0);
	/**Distance between the left and right wheels*/
	public static final Distance trackWidthY = Inches.of(25.0);

	public static record SwerveModuleConfig (
		String name,
		Transform2d moduleTransform,
		Rotation2d positiveRotVec
	) {
		public SwerveModuleConfig(String name, Transform2d moduleTransform) {
			this(
				name,
				moduleTransform,
				moduleTransform.getTranslation().getAngle().orElse(Rotation2d.ZERO).plus(Rotation2d.CCW_90DEG)
			);
		}
	}

	public static final SwerveModuleConfig[] swerveModuleConfigs = {
		new SwerveModuleConfig(
			"Front Left",
			new Transform2d(
				new Translation2d(
					trackWidthX.div(+2.0),
					trackWidthY.div(+2.0)
				),
				Rotation2d.k180deg
			)
		),
		new SwerveModuleConfig(
			"Front Right",
			new Transform2d(
				new Translation2d(
					trackWidthX.div(+2.0),
					trackWidthY.div(-2.0)
				),
				Rotation2d.k180deg
			)
		),
		new SwerveModuleConfig(
			"Back Left",
			new Transform2d(
				new Translation2d(
					trackWidthX.div(-2.0),
					trackWidthY.div(+2.0)
				),
				Rotation2d.ZERO
			)
		),
		new SwerveModuleConfig(
			"Back Right",
			new Transform2d(
				new Translation2d(
					trackWidthX.div(-2.0),
					trackWidthY.div(-2.0)
				),
				Rotation2d.k180deg
			)
		),
	};
	public static final SDSMK5NModuleConfig[] swerveModuleIOConfig = {
		new SDSMK5NModuleConfig(
			HardwareDevices.frontLeftDriveMotorID, HardwareDevices.frontLeftAzimuthMotorID, HardwareDevices.frontLeftAzimuthEncoderID,
			Rotations.of(-0.355712890625)
		),
		new SDSMK5NModuleConfig(
			HardwareDevices.frontRightDriveMotorID, HardwareDevices.frontRightAzimuthMotorID, HardwareDevices.frontRightAzimuthEncoderID,
			Rotations.of(-0.19921875)
		),
		new SDSMK5NModuleConfig(
			HardwareDevices.backLeftDriveMotorID, HardwareDevices.backLeftAzimuthMotorID, HardwareDevices.backLeftAzimuthEncoderID,
			Rotations.of(+0.4990234375)
		),
		new SDSMK5NModuleConfig(
			HardwareDevices.backRightDriveMotorID, HardwareDevices.backRightAzimuthMotorID, HardwareDevices.backRightAzimuthEncoderID,
			Rotations.of(-0.186767578125)
		),
	};

	public static final Translation2d[] moduleTranslations = Arrays.stream(swerveModuleConfigs).map(SwerveModuleConfig::moduleTransform).map(Transform2d::getTranslation).toArray(Translation2d[]::new);
	public static final Distance driveBaseRadius = Meters.of(Arrays.stream(moduleTranslations).mapToDouble(Translation2d::getNorm).max().orElse(0.5));

	public static final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(moduleTranslations);

	public static final LinearRelation wheel = LinearRelation.wheelRadius(Inches.of(2.0));

	public static final GearRatio driveMotorToWheelRatio = SDSMK5NModuleConstants.DriveRatio.R2.driveMotorToWheelRatio;
	public static final GearRatio azimuthMotorToTurretRatio = SDSMK5NModuleConstants.azimuthMotorToTurretRatio;
	public static final GearRatio azimuthEncoderToTurretRatio = SDSMK5NModuleConstants.azimuthEncoderToTurretRatio;

	public static final LinearVelocity maxModuleSpeed = wheel.angularVelocityToLinearVelocity(driveMotorToWheelRatio.applyUnsigned(RadiansPerSecond.of(DCMotor.getKrakenX60(1).freeSpeed)));

	public static final LinearVelocity maxDriveSpeed = maxModuleSpeed;
	public static final AngularVelocity maxTurnRate = RadiansPerSecond.of(maxDriveSpeed.in(MetersPerSecond) / driveBaseRadius.in(Meters));
}

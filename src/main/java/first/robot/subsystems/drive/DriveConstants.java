package first.robot.subsystems.drive;

import static org.wpilib.units.Units.Hertz;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;

import java.util.Arrays;
import java.util.Optional;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Frequency;
import org.wpilib.units.measure.LinearVelocity;

import com.ctre.phoenix6.signals.InvertedValue;

import first.robot.constants.HardwareDevices;
import first.util.hardwareID.can.CANDeviceSystemCore;
import first.util.mechanismUtil.GearRatio;
import first.util.mechanismUtil.LinearRelation;

public final class DriveConstants {
	public static final double odometryLoopFrequencyHz = 250.0;
	public static final Frequency odometryLoopFrequency = Hertz.of(odometryLoopFrequencyHz);

	/**Distance between the front and back wheels*/
	public static final Distance trackWidthX = Inches.of(25.0);
	/**Distance between the left and right wheels*/
	public static final Distance trackWidthY = Inches.of(25.0);

	public static class SwerveModuleConstants {
		public final String name;
		public final CANDeviceSystemCore driveMotorID;
		public final CANDeviceSystemCore azimuthMotorID;
		public final Optional<CANDeviceSystemCore> azimuthEncoderID;
		public final InvertedValue driveInverted;
		public final Angle encoderZeroOffset;
		public final Transform2d moduleTransform;
		public final Rotation2d positiveRotVec;
		SwerveModuleConstants(String name, CANDeviceSystemCore driveMotorID, CANDeviceSystemCore turnMotorID, Optional<CANDeviceSystemCore> azimuthEncoderID, InvertedValue driveInverted, Angle encoderZeroOffset, Transform2d moduleTransform) {
			this.name = name;
			this.driveMotorID = driveMotorID;
			this.azimuthMotorID = turnMotorID;
			this.azimuthEncoderID = azimuthEncoderID;
			this.driveInverted = driveInverted;
			this.encoderZeroOffset = encoderZeroOffset;
			this.moduleTransform = moduleTransform;
			this.positiveRotVec = this.moduleTransform.getTranslation().getAngle().orElse(Rotation2d.ZERO).plus(Rotation2d.CCW_90DEG);
		}
	}

	public static final SwerveModuleConstants[] moduleConstants = {
		new SwerveModuleConstants(
			"Front Left",
			HardwareDevices.frontLeftDriveMotorID, HardwareDevices.frontLeftAzimuthMotorID, Optional.of(HardwareDevices.frontLeftAzimuthEncoderID),
			InvertedValue.CounterClockwise_Positive,
			Rotations.of(-0.355712890625),
			new Transform2d(
				new Translation2d(
					trackWidthX.div(+2.0),
					trackWidthY.div(+2.0)
				),
				Rotation2d.k180deg
			)
		),
		new SwerveModuleConstants(
			"Front Right",
			HardwareDevices.frontRightDriveMotorID, HardwareDevices.frontRightAzimuthMotorID, Optional.of(HardwareDevices.frontRightAzimuthEncoderID),
			InvertedValue.CounterClockwise_Positive,
			Rotations.of(-0.19921875),
			new Transform2d(
				new Translation2d(
					trackWidthX.div(+2.0),
					trackWidthY.div(-2.0)
				),
				Rotation2d.k180deg
			)
		),
		new SwerveModuleConstants(
			"Back Left",
			HardwareDevices.backLeftDriveMotorID, HardwareDevices.backLeftAzimuthMotorID, Optional.of(HardwareDevices.backLeftAzimuthEncoderID),
			InvertedValue.CounterClockwise_Positive,
			Rotations.of(+0.4990234375),
			new Transform2d(
				new Translation2d(
					trackWidthX.div(-2.0),
					trackWidthY.div(+2.0)
				),
				Rotation2d.ZERO
			)
		),
		new SwerveModuleConstants(
			"Back Right",
			HardwareDevices.backRightDriveMotorID, HardwareDevices.backRightAzimuthMotorID, Optional.of(HardwareDevices.backRightAzimuthEncoderID),
			InvertedValue.CounterClockwise_Positive,
			Rotations.of(-0.186767578125),
			new Transform2d(
				new Translation2d(
					trackWidthX.div(-2.0),
					trackWidthY.div(-2.0)
				),
				Rotation2d.k180deg
			)
		),
	};
	public static final Translation2d[] moduleTranslations = Arrays.stream(moduleConstants).map((a) -> a.moduleTransform.getTranslation()).toArray(Translation2d[]::new);
	public static final Distance driveBaseRadius = Meters.of(Arrays.stream(moduleTranslations).mapToDouble((t) -> t.getNorm()).max().orElse(0.5));

	public static final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(moduleTranslations);

	public static final LinearRelation wheel = LinearRelation.wheelRadius(Inches.of(2.0));

	public static final GearRatio driveMotorToWheelRatio = new GearRatio()
		.gear(14).gear(54).axle()
		.gear(32).gear(25).axle()
		.gear(15).gear(30).axle()
	;
	public static final GearRatio azimuthMotorToEncoderRatio = new GearRatio()
		.gear(11).gear(41).axle()
		.gear(7).gear(49).axle()
	;
	public static final GearRatio azimuthEncoderToTurretRatio = new GearRatio()

	;
	public static final GearRatio azimuthMotorToTurretRatio = azimuthMotorToEncoderRatio.then(azimuthEncoderToTurretRatio);

	public static final LinearVelocity maxModuleSpeed = wheel.angularVelocityToLinearVelocity(driveMotorToWheelRatio.applyUnsigned(RadiansPerSecond.of(DCMotor.getKrakenX60(1).freeSpeed)));

	public static final LinearVelocity maxDriveSpeed = maxModuleSpeed;
	public static final AngularVelocity maxTurnRate = RadiansPerSecond.of(maxDriveSpeed.in(MetersPerSecond) / driveBaseRadius.in(Meters));
}

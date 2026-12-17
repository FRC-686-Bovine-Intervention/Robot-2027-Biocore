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
import com.ctre.phoenix6.signals.SensorDirectionValue;

import first.robot.constants.HardwareDevices;
import first.util.hardwareID.can.CANDeviceSystemCore;
import first.util.mechanismUtil.GearRatio;
import first.util.mechanismUtil.LinearRelation;

public final class DriveConstants {
	public static final double odometryLoopFrequencyHz = 250.0;
	public static final Frequency odometryLoopFrequency = Hertz.of(odometryLoopFrequencyHz);

	/**Distance between the front and back wheels*/
	public static final Distance trackWidthX = Inches.of(25.5);
	/**Distance between the left and right wheels*/
	public static final Distance trackWidthY = Inches.of(25.5);

	public static class ModuleConfig {
		public final String name;
		public final CANDeviceSystemCore driveMotorID;
		public final CANDeviceSystemCore azimuthMotorID;
		public final Optional<CANDeviceSystemCore> azimuthEncoderID;
		public final InvertedValue azimuthMotorInverted;
		public final SensorDirectionValue azimuthEncoderInverted;
		public final Angle encoderZeroOffset;
		public final Transform2d moduleTransform;
		public final Rotation2d positiveRotVec;
		ModuleConfig(
			String name,
			CANDeviceSystemCore driveMotorID,
			CANDeviceSystemCore azimuthMotorID,
			Optional<CANDeviceSystemCore> azimuthEncoderID,
			InvertedValue azimuthMotorInverted,
			SensorDirectionValue azimuthEncoderInverted,
			Angle encoderZeroOffset,
			Transform2d moduleTransform
		) {
			this.name = name;
			this.driveMotorID = driveMotorID;
			this.azimuthMotorID = azimuthMotorID;
			this.azimuthEncoderID = azimuthEncoderID;
			this.azimuthMotorInverted = azimuthMotorInverted;
			this.azimuthEncoderInverted = azimuthEncoderInverted;
			this.encoderZeroOffset = encoderZeroOffset;
			this.moduleTransform = moduleTransform;
			this.positiveRotVec = this.moduleTransform.getTranslation().getAngle().orElse(Rotation2d.ZERO).plus(Rotation2d.CCW_PI_2);
		}
	}

	public static final ModuleConfig[] moduleConstants = {
		new ModuleConfig(
			"Front Left",
			HardwareDevices.frontLeftDriveMotorID, HardwareDevices.frontLeftAzimuthMotorID, Optional.of(HardwareDevices.frontLeftAzimuthEncoderID),
			InvertedValue.CounterClockwise_Positive,
			SensorDirectionValue.CounterClockwise_Positive,
			Rotations.of(0.3238442),
			new Transform2d(
				new Translation2d(
					trackWidthX.div(+2),
					trackWidthY.div(+2)
				),
				Rotation2d.CCW_90DEG
			)
		),
		new ModuleConfig(
			"Front Right",
			HardwareDevices.frontRightDriveMotorID, HardwareDevices.frontRightAzimuthMotorID, Optional.of(HardwareDevices.frontRightAzimuthEncoderID),
			InvertedValue.CounterClockwise_Positive,
			SensorDirectionValue.CounterClockwise_Positive,
			Rotations.of(0.8459126),
			new Transform2d(
				new Translation2d(
					trackWidthX.div(+2),
					trackWidthY.div(-2)
				),
				Rotation2d.ZERO
			)
		),
		new ModuleConfig(
			"Back Left",
			HardwareDevices.backLeftDriveMotorID, HardwareDevices.backLeftAzimuthMotorID, Optional.of(HardwareDevices.backLeftAzimuthEncoderID),
			InvertedValue.CounterClockwise_Positive,
			SensorDirectionValue.CounterClockwise_Positive,
			Rotations.of(0.000863050503),
			new Transform2d(
				new Translation2d(
					trackWidthX.div(-2),
					trackWidthY.div(+2)
				),
				Rotation2d.k180deg
			)
		),
		new ModuleConfig(
			"Back Right",
			HardwareDevices.backRightDriveMotorID, HardwareDevices.backRightAzimuthMotorID, Optional.of(HardwareDevices.backRightAzimuthEncoderID),
			InvertedValue.CounterClockwise_Positive,
			SensorDirectionValue.CounterClockwise_Positive,
			Rotations.of(0.5872595),
			new Transform2d(
				new Translation2d(
					trackWidthX.div(-2),
					trackWidthY.div(-2)
				),
				Rotation2d.CCW_90DEG
			)
		),
	};
	public static final Translation2d[] moduleTranslations = Arrays.stream(DriveConstants.moduleConstants).map((a) -> a.moduleTransform.getTranslation()).toArray(Translation2d[]::new);
	public static final Distance driveBaseRadius = Meters.of(Arrays.stream(DriveConstants.moduleTranslations).mapToDouble((t) -> t.getNorm()).max().orElse(0.5));

	public static final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(DriveConstants.moduleTranslations);

	public static final LinearRelation wheel = LinearRelation.wheelRadius(Inches.of(1.4835686288396965));

	public static final GearRatio driveMotorToWheelRatio = new GearRatio()
		.gear(14).gear(22).axle()
		.gear(15).gear(45).axle()
	;
	public static final GearRatio azimuthMotorToEncoderRatio = new GearRatio()
		.planetary(GearRatio.ULTRAPLANETARY_3_1)
		.planetary(GearRatio.ULTRAPLANETARY_4_1)
		.gear(14).gear(62).axle()
	;
	public static final GearRatio azimuthEncoderToCarriageRatio = new GearRatio()

	;
	public static final GearRatio azimuthMotorToCarriageRatio = DriveConstants.azimuthMotorToEncoderRatio.then(DriveConstants.azimuthEncoderToCarriageRatio);

	public static final LinearVelocity maxModuleSpeed = DriveConstants.wheel.angularVelocityToLinearVelocity(DriveConstants.driveMotorToWheelRatio.applyUnsigned(RadiansPerSecond.of(DCMotor.getFalcon500(1).freeSpeed)));

	public static final LinearVelocity maxDriveSpeed = DriveConstants.maxModuleSpeed;
	public static final AngularVelocity maxTurnRate = RadiansPerSecond.of(DriveConstants.maxDriveSpeed.in(MetersPerSecond) / DriveConstants.driveBaseRadius.in(Meters));
}

package first.robot.subsystems.drive.swerveModules.maxSwerve;

import org.wpilib.units.measure.Angle;

import first.util.hardwareID.can.CANDevicePhoenix6Support;
import first.util.hardwareID.can.CANDeviceRevSupport;
import first.util.mechanismUtil.GearRatio;

public class MAXSwerveModuleConstants {
	public static enum DriveRatio {
		Low(new GearRatio()
			.gear(12).gear(22).axle()
			.gear(15).gear(45).axle()
		),
		Medium(new GearRatio()
			.gear(13).gear(22).axle()
			.gear(15).gear(45).axle()
		),
		High(new GearRatio()
			.gear(14).gear(22).axle()
			.gear(15).gear(45).axle()
		),
		ExtraHigh1(new GearRatio()
			.gear(14).gear(21).axle()
			.gear(15).gear(45).axle()
		),
		ExtraHigh2(new GearRatio()
			.gear(14).gear(20).axle()
			.gear(15).gear(45).axle()
		),
		ExtraHigh3(new GearRatio()
			.gear(15).gear(20).axle()
			.gear(15).gear(45).axle()
		),
		ExtraHigh4(new GearRatio()
			.gear(16).gear(20).axle()
			.gear(15).gear(45).axle()
		),
		ExtraHigh5(new GearRatio()
			.gear(16).gear(19).axle()
			.gear(15).gear(45).axle()
		),
		;
		public final GearRatio driveMotorToWheelRatio;
		DriveRatio(GearRatio driveMotorToWheelRatio) {
			this.driveMotorToWheelRatio = driveMotorToWheelRatio;
		}
	}

	public static final GearRatio azimuthMotorToTurretRatio = new GearRatio()
		.planetary(GearRatio.ULTRAPLANETARY_3_1)
		.planetary(GearRatio.ULTRAPLANETARY_4_1)
		.gear(14).gear(62).axle()
	;
	public static final GearRatio azimuthEncoderToTurretRatio = new GearRatio()

	;

	public static record MAXSwerveModuleConfig (
		CANDevicePhoenix6Support driveMotorID,
		CANDeviceRevSupport azimuthMotorID,
		Angle encoderZeroOffset
	) {

	}
}

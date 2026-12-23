package first.robot.subsystems.drive.swerveModules.sdsMK5N;

import org.wpilib.units.measure.Angle;

import first.util.hardwareID.can.CANDevicePhoenix6Support;
import first.util.mechanismUtil.GearRatio;

public class SDSMK5NModuleConstants {
	public static enum DriveRatio {
		R1(new GearRatio()
			.gear(12).gear(54).axle()
			.gear(32).gear(25).axle()
			.gear(15).gear(30).axle()
		),
		R2(new GearRatio()
			.gear(14).gear(54).axle()
			.gear(32).gear(25).axle()
			.gear(15).gear(30).axle()
		),
		R3(new GearRatio()
			.gear(16).gear(54).axle()
			.gear(32).gear(25).axle()
			.gear(15).gear(30).axle()
		),
		;
		public final GearRatio driveMotorToWheelRatio;
		DriveRatio(GearRatio driveMotorToWheelRatio) {
			this.driveMotorToWheelRatio = driveMotorToWheelRatio;
		}
	}

	public static final GearRatio azimuthMotorToTurretRatio = new GearRatio()
		.gear(11).gear(41).axle()
		.gear(7).gear(49).axle()
	;
	public static final GearRatio azimuthEncoderToTurretRatio = new GearRatio()

	;


	public static record SDSMK5NModuleConfig (
		CANDevicePhoenix6Support driveMotorID,
		CANDevicePhoenix6Support azimuthMotorID,
		CANDevicePhoenix6Support azimuthEncoderID,
		Angle encoderZeroOffset
	) {

	}
}

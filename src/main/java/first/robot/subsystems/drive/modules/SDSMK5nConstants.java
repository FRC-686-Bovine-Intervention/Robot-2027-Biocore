package first.robot.subsystems.drive.modules;

import first.util.mechanismUtil.GearRatio;

public class SDSMK5nConstants {
	

	public static final GearRatio azimuthMotorToEncoderRatio = new GearRatio()
		.gear(11).gear(41).axle()
		.gear(7).gear(49).axle()
	;
	public static final GearRatio azimuthEncoderToCarriageRatio = new GearRatio()

	;

	public static enum SDSMK5nDriveRatio {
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
		public final GearRatio gearRatio;
		SDSMK5nDriveRatio(GearRatio gearRatio) {
			this.gearRatio = gearRatio;
		}
	}
}

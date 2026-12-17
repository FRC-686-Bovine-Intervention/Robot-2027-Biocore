package first.robot.subsystems.drive.modules;

import first.util.mechanismUtil.GearRatio;

public class RevMaxSwerveConstants {
	
	public static final GearRatio azimuthMotorToCarriageRatio = new GearRatio()
		
	;

	public static enum RevMaxSwerveDriveRatio {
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
		public final GearRatio gearRatio;
		RevMaxSwerveDriveRatio(GearRatio gearRatio) {
			this.gearRatio = gearRatio;
		}
	}
}

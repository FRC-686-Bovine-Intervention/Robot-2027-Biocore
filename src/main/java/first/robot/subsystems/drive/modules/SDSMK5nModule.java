package first.robot.subsystems.drive.modules;

import first.robot.subsystems.drive.DriveConstants.ModuleConfig;

public class SDSMK5nModule extends Module {
	
	public SDSMK5nModule(ModuleIO io, ModuleConfig config) {
		super(io, config);
	}

	@Override
	public void periodic() {
		
		super.periodic();
	}

	public static class DriveRatioSelector {
		private static DriveRatioSelector instance = null;
		private static DriveRatioSelector getInstance() {if (instance == null) {DriveRatioSelector.instance = new DriveRatioSelector();} return DriveRatioSelector.instance;}


	}
}

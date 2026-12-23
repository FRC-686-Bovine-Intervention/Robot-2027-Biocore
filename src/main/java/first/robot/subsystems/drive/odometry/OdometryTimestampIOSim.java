package first.robot.subsystems.drive.odometry;

import org.wpilib.system.Timer;

public class OdometryTimestampIOSim implements OdometryTimestampIO {
	public OdometryTimestampIOSim() {}

	@Override
	public void updateInputs(OdometryTimestampIOInputs inputs) {
		inputs.timestamps = new double[] {
			Timer.getTimestamp(),
		};
	}
}

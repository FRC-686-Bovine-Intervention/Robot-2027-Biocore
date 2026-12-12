package first.util.robotSkeleton;

import java.util.ArrayList;
import java.util.List;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

public class CameraMount extends ChildBase {
	public static final String key = "Camera Overrides";
	private static final List<CameraMount> cameraOverrides = new ArrayList<>();

	public CameraMount(Transform3d base) {
		super(base);
		CameraMount.cameraOverrides.add(this);
	}

	public static void logOverrides() {
		Logger.recordOutput(
			CameraMount.key,
			CameraMount.cameraOverrides.stream().map(CameraMount::getFieldRelativePose).toArray(Pose3d[]::new)
		);
	}
}

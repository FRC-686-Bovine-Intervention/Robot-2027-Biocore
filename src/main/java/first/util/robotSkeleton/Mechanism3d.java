package first.util.robotSkeleton;

import java.util.Arrays;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N3;
import org.wpilib.units.Unit;

public abstract class Mechanism3d<U extends Unit> extends ChildBase {
	public static final String key = "Mechanism3d";

	protected final Vector<N3> axis;
	protected Transform3d transform = Transform3d.ZERO;

	private static Mechanism3d<?>[] mechanisms = new Mechanism3d[0];
	public static void registerMechs(Mechanism3d<?>... mechs) {
		Mechanism3d.mechanisms = mechs;
	}

	public static void logAscopeComponents() {
		Logger.recordOutput(
			Mechanism3d.key + "/Mechs",
			Arrays.stream(Mechanism3d.mechanisms).map(Mechanism3d::getRobotRelativeTransform).toArray(Transform3d[]::new)
		);
	}
	public static void logAscopeAxes() {
		Logger.recordOutput(
			Mechanism3d.key + "/Axes",
			Arrays.stream(Mechanism3d.mechanisms).map(Mechanism3d::getFieldRelativePose).toArray(Pose3d[]::new)
		);
	}

	public Mechanism3d(Transform3d base, Vector<N3> axis) {
		super(base);
		this.axis = axis;
	}

	@Override
	public Transform3d getRobotRelativeTransformAtTimestamp(double timestampSecs) {
		return super.getRobotRelativeTransformAtTimestamp(timestampSecs).plus(this.transform);
	}

	@Override
	public Pose3d getFieldRelativePoseAtTimestamp(double timestampSecs) {
		return super.getFieldRelativePoseAtTimestamp(timestampSecs).plus(this.transform);
	}
}

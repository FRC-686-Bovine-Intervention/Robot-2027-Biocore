package first.util.robotSkeleton.angular;

import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N3;

public class ArmMech extends AngularMech {
	public static final Vector<N3> axis = VecBuilder.fill(
		+0.0,
		-1.0,
		+0.0
	);

	public ArmMech(Transform3d base) {
		super(base, ArmMech.axis);
	}
}

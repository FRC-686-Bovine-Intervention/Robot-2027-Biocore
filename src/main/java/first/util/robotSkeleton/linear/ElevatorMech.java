package first.util.robotSkeleton.linear;

import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N3;

public class ElevatorMech extends LinearMech {
	public static final Vector<N3> axis = VecBuilder.fill(
		+0.0,
		+0.0,
		+1.0
	);

	public ElevatorMech(Transform3d base) {
		super(base, ElevatorMech.axis);
	}
}

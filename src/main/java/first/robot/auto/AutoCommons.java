package first.robot.auto;

import java.util.Optional;

import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import first.robot.PoseEstimation;
import first.util.flipping.AllianceFlipped;

public class AutoCommons {
	public static Command setOdometryFlipped(AllianceFlipped<Pose2d> pose) {
		return Command
			.noRequirements((co) -> {
				PoseEstimation.getInstance().resetPose(pose.getOurs());
			})
			.named("Reset Pose")
		;
	}

	public static AllianceFlipped<Trajectory<SwerveSample>> loadBlueChoreoTrajectory(String name) {
		final Optional<Trajectory<SwerveSample>> traj = Choreo.loadTrajectory(name);
		if (traj.isEmpty()) {
			throw new NullPointerException("No such Choreo trajectory: " + name);
		}
		return AllianceFlipped.fromBlue(traj.get());
	}
}

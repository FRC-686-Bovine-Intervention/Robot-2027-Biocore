package first.robot.subsystems.drive.commands;

import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;

import java.util.Set;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Distance;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import first.robot.PoseEstimation;
import first.robot.subsystems.drive.Drive;
import first.util.loggerUtil.tunables.LoggedTunable;
import first.util.mechanismUtil.PIDGains;

public class FollowTrajectoryCommand implements Command {
	private final Set<Mechanism> requirements;

	private final Drive drive;
	private final Trajectory<SwerveSample> trajectory;
	private final Timer trajectoryTimer = new Timer();
	private final boolean endWhenFinished;

	private static final LoggedTunable<Distance> MAX_ERROR = LoggedTunable.from("Drive/Trajectory Following/Max Error", Inches::of, 36.0);
	private static final LoggedTunable<PIDGains> FOLLOWING_TRANS_PID_GAINS = LoggedTunable.from("Drive/Trajectory Following/Following PIDs/Trans PID", new PIDGains(
		6.0,
		0.0,
		0.0
	));
	private static final LoggedTunable<PIDGains> FOLLOWING_ROT_PID_GAINS = LoggedTunable.from("Drive/Trajectory Following/Following PIDs/Rot PID", new PIDGains(
		3.5,
		0.0,
		0.0
	));
	private static final LoggedTunable<PIDGains> CATCHUP_TRANS_PID_GAINS = LoggedTunable.from("Drive/Trajectory Following/Catchup PIDs/Trans PID", new PIDGains(
		8.0,
		0.0,
		0.0
	));
	private static final LoggedTunable<PIDGains> CATCHUP_ROT_PID_GAINS = LoggedTunable.from("Drive/Trajectory Following/Catchup PIDs/Rot PID", new PIDGains(
		3.5,
		0.0,
		0.0
	));

	private final PIDController followingTranslationalPID = FollowTrajectoryCommand.FOLLOWING_TRANS_PID_GAINS.get().update(new PIDController(0.0, 0.0, 0.0));
	private final PIDController followingRotationalPID = FollowTrajectoryCommand.FOLLOWING_ROT_PID_GAINS.get().update(new PIDController(0.0, 0.0, 0.0));

	private final PIDController catchupTranslationalPID = FollowTrajectoryCommand.CATCHUP_TRANS_PID_GAINS.get().update(new PIDController(0.0, 0.0, 0.0));
	private final PIDController catchupRotationalPID = FollowTrajectoryCommand.CATCHUP_ROT_PID_GAINS.get().update(new PIDController(0.0, 0.0, 0.0));

	public FollowTrajectoryCommand(Drive drive, Trajectory<SwerveSample> trajectory, boolean endWhenFinished) {
		this.drive = drive;
		this.requirements = Set.of(this.drive.translationSubsystem, this.drive.rotationalSubsystem);
		this.trajectory = trajectory;
		this.endWhenFinished = endWhenFinished;
	}

	@Override
	public String name() {
		return "Follow Trajectory";
	}

	@Override
	public Set<Mechanism> requirements() {
		return this.requirements;
	}

	@Override
	public void run(Coroutine coroutine) {
		if (FollowTrajectoryCommand.FOLLOWING_TRANS_PID_GAINS.hasChanged(this.hashCode())) {
			FollowTrajectoryCommand.FOLLOWING_TRANS_PID_GAINS.get().update(this.followingTranslationalPID);
		}
		if (FollowTrajectoryCommand.FOLLOWING_ROT_PID_GAINS.hasChanged(this.hashCode())) {
			FollowTrajectoryCommand.FOLLOWING_ROT_PID_GAINS.get().update(this.followingRotationalPID);
		}
		if (FollowTrajectoryCommand.CATCHUP_TRANS_PID_GAINS.hasChanged(this.hashCode())) {
			FollowTrajectoryCommand.CATCHUP_TRANS_PID_GAINS.get().update(this.catchupTranslationalPID);
		}
		if (FollowTrajectoryCommand.CATCHUP_ROT_PID_GAINS.hasChanged(this.hashCode())) {
			FollowTrajectoryCommand.CATCHUP_ROT_PID_GAINS.get().update(this.catchupRotationalPID);
		}
		this.trajectoryTimer.reset();

		while (true) {
			final var robotPose = PoseEstimation.getInstance().getEstimatedGlobalPose();
			final var sample = this.trajectory.sampleAt(this.trajectoryTimer.get(), false).get();
			final var errX = sample.x - robotPose.getX();
			final var errY = sample.y - robotPose.getY();
			final var errTheta = MathUtil.angleModulus(sample.heading - robotPose.getRotation().getRadians());
			final var distanceFromSetpointMeters = Math.hypot(errX, errY);

			final var errXNorm = errX / distanceFromSetpointMeters;
			final var errYNorm = errY / distanceFromSetpointMeters;

			if (distanceFromSetpointMeters > FollowTrajectoryCommand.MAX_ERROR.get().in(Meters)) {
				this.trajectoryTimer.stop();
			} else {
				this.trajectoryTimer.start();
			}

			final double transPidOut;
			final double rotPidOut;

			final double vX;
			final double vY;
			final double omega;
			// double aX;
			// double aY;
			// double alpha;
			if (this.trajectoryTimer.isRunning()) {
				vX = sample.vx;
				vY = sample.vy;
				omega = sample.omega;
				// aX = sample.ax;
				// aY = sample.ay;
				// alpha = sample.alpha;
				transPidOut = this.followingTranslationalPID.calculate(0.0, distanceFromSetpointMeters);
				rotPidOut = this.followingRotationalPID.calculate(0.0, errTheta);
			} else {
				vX = 0.0;
				vY = 0.0;
				omega = 0.0;
				// aX = 0.0;
				// aY = 0.0;
				// alpha = 0.0;
				transPidOut = this.catchupTranslationalPID.calculate(0.0, distanceFromSetpointMeters);
				rotPidOut = this.catchupRotationalPID.calculate(0.0, errTheta);
			}

			final var pidX = transPidOut * errXNorm;
			final var pidY = transPidOut * errYNorm;
			final var pidOmega = rotPidOut;

			final var fieldVX = vX + pidX;
			final var fieldVY = vY + pidY;
			final var fieldOmega = omega + pidOmega;

			final var robotVX = fieldVX * +robotPose.getRotation().getCos() + fieldVY * +robotPose.getRotation().getSin();
			final var robotVY = fieldVX * -robotPose.getRotation().getSin() + fieldVY * +robotPose.getRotation().getCos();
			final var robotOmega = fieldOmega;

			// var robotAX = aX * +robotPose.getRotation().getCos() + aY * +robotPose.getRotation().getSin();
			// var robotAY = aX * -robotPose.getRotation().getSin() + aY * +robotPose.getRotation().getCos();
			// var robotAlpha = alpha;

			Logger.recordOutput("Trajectory/Setpoint Pose", sample.getPose());
			Logger.recordOutput("Trajectory/Is Iterating Path", this.trajectoryTimer.isRunning());
			// Logger.recordOutput("Trajectory/Setpoint Speeds", DriveConstants.kinematics.toSwerveModuleStates(ChassisSpeeds.fromFieldRelativeSpeeds(sample.getChassisSpeeds(), sample.getPose().getRotation())));
			// Logger.recordOutput("Trajectory/Raw sample", sample);

			this.drive.runRobotSpeeds(
				robotVX,
				robotVY,
				robotOmega
			);

			if (this.endWhenFinished && this.trajectoryTimer.get() > this.trajectory.getTotalTime()) {
				break;
			}

			coroutine.yield();
		}
	}

	@Override
	public void onExit() {
		this.trajectoryTimer.stop();
		this.drive.stop();
	}
}

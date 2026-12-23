package first.robot;

import static org.wpilib.units.Units.Seconds;

import java.util.HashMap;
import java.util.Map;
import java.util.NoSuchElementException;
import java.util.Optional;

import org.ejml.simple.SimpleMatrix;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Nat;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Time;

import first.robot.constants.FieldConstants;
import first.robot.subsystems.drive.DriveConstants;
import first.util.loggerUtil.tunables.LoggedTunable;
import first.util.robotSkeleton.Bone;

public class PoseEstimation {
	private static final PoseEstimation instance = new PoseEstimation();
	public static PoseEstimation getInstance() { return PoseEstimation.instance; }

	public final Bone root = new Bone() {
		@Override
		public Transform3d getRobotRelativeTransformAtTimestamp(double timestampSecs) {
			return Transform3d.ZERO;
		}

		@Override
		public Pose3d getFieldRelativePose() {
			return new Pose3d(getEstimatedGlobalPose());
		}

		@Override
		public Pose3d getFieldRelativePoseAtTimestamp(double timestampSecs) {
			final var odometryPoseNow = odometryPose;
			final var odometryPoseAtTimestamp = odometryPoseBuffer.getSample(timestampSecs).orElse(odometryPoseNow);
			final var odometryMovementSinceTimestamp = new Transform2d(odometryPoseNow, odometryPoseAtTimestamp);
			final var estimatedGlobalPose = getEstimatedGlobalPose();
			return new Pose3d(estimatedGlobalPose.plus(odometryMovementSinceTimestamp));
		}
	};

	private static final Matrix<N3, N1> odometryStateStdDevs = VecBuilder.fill(0.003, 0.003, 0.002);
	private static final Matrix<N3, N1> qStdDevs = new Matrix<>(Nat.N3(), Nat.N1());
	static {
		for (int i = 0; i < 3; i++) {
			PoseEstimation.qStdDevs.set(i, 0, Math.pow(PoseEstimation.odometryStateStdDevs.get(i, 0), 2));
		}
	}

	public static final Time poseBufferSize = Seconds.of(2.0);
	private final TimeInterpolatableBuffer<Pose2d> odometryPoseBuffer = TimeInterpolatableBuffer.createBuffer(PoseEstimation.poseBufferSize.in(Seconds));

	private Pose2d estimatedGlobalPose = Pose2d.ZERO;
	private Pose2d odometryPose = Pose2d.ZERO;
	private Rotation3d gyroOffset = Rotation3d.ZERO;

	private final SimpleMatrix forwardKinematics;

	private static final LoggedTunable<Time> txtyStaleTime = LoggedTunable.from("PoseEstimation/TxTy Stale Time", Seconds::of, 0.2);
	private final Map<Integer, TxTyObservation> txtyObservations = new HashMap<>(FieldConstants.fieldAprilTags.size());

	private PoseEstimation() {
		final var inverseKinematics = new SimpleMatrix(DriveConstants.moduleTranslations.length * 2, 3);
		for (int i = 0; i < DriveConstants.moduleTranslations.length; i++) {
			inverseKinematics.setRow(i * 2 + 0, 0, 1, 0, -DriveConstants.moduleTranslations[i].getY());
			inverseKinematics.setRow(i * 2 + 1, 0, 0, 1, +DriveConstants.moduleTranslations[i].getX());
		}
		this.forwardKinematics = inverseKinematics.pseudoInverse();
	}

	public void log() {
		Logger.recordOutput("PoseEstimation/OdometryPose", this.odometryPose);
		Logger.recordOutput("PoseEstimation/EstimatedGlobalPose", this.getEstimatedGlobalPose());

		for (final var observation : this.txtyObservations.values()) {
			Logger.recordOutput("PoseEstimation/TxTyObservations/Timestamps/Tag " + Integer.toString(observation.tagID()), observation.timestamp());
			Logger.recordOutput("PoseEstimation/TxTyObservations/Poses/Tag " + Integer.toString(observation.tagID()), observation.pose());
		}
	}

	public Pose2d getEstimatedGlobalPose() {
		return this.estimatedGlobalPose;
	}

	public void resetPose(Pose2d pose) {
		final var gyroOffsetYaw = this.gyroOffset.toRotation2d();
		final var gyroOffsetNoYaw = this.gyroOffset.relativeTo(new Rotation3d(gyroOffsetYaw));

		this.gyroOffset = new Rotation3d(pose.getRotation().minus(this.odometryPose.getRotation().minus(gyroOffsetYaw))).rotateBy(gyroOffsetNoYaw);
		this.estimatedGlobalPose = pose;
		this.odometryPose = pose;
		this.odometryPoseBuffer.clear();
	}

	public void addOdometryObservation(OdometryObservation observation) {
		final var moduleDeltasVector = new SimpleMatrix(DriveConstants.moduleTranslations.length * 2, 1);
		for (int i = 0; i < DriveConstants.moduleTranslations.length; i++) {
			final var dx = observation.endModulePositions()[i].distance - observation.startModulePositions()[i].distance;
			final var dTheta = observation.endModulePositions()[i].angle.minus(observation.startModulePositions()[i].angle);

			final double s;
			final double c;
			if (Math.abs(dTheta.getRadians()) < 1E-9) {
				s = 1.0 - 1.0 / 6.0 * dTheta.getRadians() * dTheta.getRadians();
				c = 0.5 * dTheta.getRadians();
			} else {
				s = dTheta.getSin() / dTheta.getRadians();
				c = (1 - dTheta.getCos()) / dTheta.getRadians();
			}

			final var x = dx * s;
			final var y = dx * c;

			final var moduleDisplacementX = x * observation.startModulePositions()[i].angle.getCos() - y * observation.startModulePositions()[i].angle.getSin();
			final var moduleDisplacementY = x * observation.startModulePositions()[i].angle.getSin() + y * observation.startModulePositions()[i].angle.getCos();

			moduleDeltasVector.set(i * 2 + 0, 0, moduleDisplacementX);
			moduleDeltasVector.set(i * 2 + 1, 0, moduleDisplacementY);
		}

		final var chassisDeltaVector = this.forwardKinematics.mult(moduleDeltasVector);
		final var twist = new Twist2d(
			chassisDeltaVector.get(0, 0),
			chassisDeltaVector.get(1, 0),
			chassisDeltaVector.get(2, 0)
		);

		final var lastOdometryPose = this.odometryPose;
		this.odometryPose = this.odometryPose.transformBy(twist.exp());

		if (observation.gyroRotation.isPresent()) {
			this.odometryPose = new Pose2d(this.odometryPose.getTranslation(), observation.gyroRotation.get().rotateBy(this.gyroOffset).toRotation2d());
		}

		this.odometryPoseBuffer.addSample(observation.timestamp(), this.odometryPose);

		final var finalTwist = lastOdometryPose.minus(this.odometryPose).log();
		this.estimatedGlobalPose = this.estimatedGlobalPose.transformBy(finalTwist.exp());
	}

	public void addVisionObservation(VisionObservation observation) {
		try {
			if (this.odometryPoseBuffer.getInternalBuffer().lastKey() - PoseEstimation.poseBufferSize.in(Seconds) > observation.timestamp()) {
				return;
			}
		} catch (NoSuchElementException e) {
			return;
		}
		final var sample = this.odometryPoseBuffer.getSample(observation.timestamp());
		if (sample.isEmpty()) { return; }

		final var sampleToOdometryTransform = new Transform2d(sample.get(), this.odometryPose);
		final var odometryToSampleTransform = new Transform2d(this.odometryPose, sample.get());

		final var globalEstimateAtTime = this.estimatedGlobalPose.plus(odometryToSampleTransform);

		final var r = new double[3];
		for (int i = 0; i < 3; i++) {
			r[i] = observation.stdDevs().get(i, 0) * observation.stdDevs().get(i, 0);
		}
		final var visionK = new Matrix<>(Nat.N3(), Nat.N3());
		for (int row = 0; row < 3; row++) {
			final double stdDev = PoseEstimation.qStdDevs.get(row, 0);
			if (stdDev == 0.0) {
				visionK.set(row, row, 0.0);
			} else {
				visionK.set(row, row, stdDev / (stdDev + Math.sqrt(stdDev * r[row])));
			}
		}

		final var globalEstimateAtTimeToObservation = new Transform2d(globalEstimateAtTime, observation.pose());
		final var kTimesTransform = visionK.times(
			VecBuilder.fill(
				globalEstimateAtTimeToObservation.getX(),
				globalEstimateAtTimeToObservation.getY(),
				globalEstimateAtTimeToObservation.getRotation().getRadians()
			)
		);
		final var scaledTransform = new Transform2d(
			kTimesTransform.get(0, 0),
			kTimesTransform.get(1, 0),
			Rotation2d.fromRadians(kTimesTransform.get(2, 0))
		);

		this.estimatedGlobalPose = globalEstimateAtTime.plus(scaledTransform).plus(sampleToOdometryTransform);
	}

	public void addTxTyObservation(TxTyObservation observation) {
		final var tagID = observation.tagID();
		final var previousObservation = this.txtyObservations.get(tagID);
		if (previousObservation == null || observation.timestamp() > previousObservation.timestamp()) {
			this.txtyObservations.put(tagID, observation);
		}
	}

	public Optional<Pose2d> getRobotPoseFromTag(int tagID) {
		final var observation = this.txtyObservations.get(tagID);

		if (observation == null) {
			return Optional.empty();
		}

		if (Timer.getTimestamp() - observation.timestamp() >= txtyStaleTime.get().in(Seconds)) {
			return Optional.empty();
		}

		final var odometrySample = this.odometryPoseBuffer.getSample(observation.timestamp());

		if (odometrySample.isEmpty()) {
			return Optional.empty();
		}

		return Optional.of(observation.pose().plus(new Transform2d(odometrySample.get(), this.odometryPose)));
	}

	public boolean isTagStale(int tagID) {
		final var observation = this.txtyObservations.get(tagID);

		if (observation == null) {
			return true;
		}

		if (Timer.getTimestamp() - observation.timestamp() >= txtyStaleTime.get().in(Seconds)) {
			return true;
		}

		return false;
	}

	public static record OdometryObservation(
		double timestamp,
		Optional<Rotation3d> gyroRotation,
		SwerveModulePosition[] startModulePositions,
		SwerveModulePosition[] endModulePositions
	) {}
	public static record VisionObservation(
		double timestamp,
		Pose2d pose,
		Matrix<N3, N1> stdDevs
	) {}
	public static record TxTyObservation(
		double timestamp,
		int tagID,
		Pose2d pose
	) {}
}

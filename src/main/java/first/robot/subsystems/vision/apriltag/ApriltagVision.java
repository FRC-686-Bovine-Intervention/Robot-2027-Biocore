package first.robot.subsystems.vision.apriltag;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import org.littletonrobotics.junction.Logger;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;

import first.robot.PoseEstimation;
import first.robot.PoseEstimation.TxTyObservation;
import first.robot.PoseEstimation.VisionObservation;
import first.robot.constants.FieldConstants;
import first.util.LoggedTracer;
import first.util.loggerUtil.tunables.LoggedTunable;
import first.util.loggerUtil.tunables.LoggedTunableNumber;

public class ApriltagVision {
	private final ApriltagPipeline pipelines[];

	private static final LoggedTunable<Distance> zTolerance = LoggedTunable.from("Subsystems/Vision/Apriltags/Filtering/Z Tolerance", Inches::of, 18.0);
	private static final LoggedTunable<Angle> gyroTolerance = LoggedTunable.from("Subsystems/Vision/Apriltags/Filtering/Gyro Tolerance", Degrees::of, 10.0);
	private static final LoggedTunableNumber xyStdDevCoef = LoggedTunable.from("Subsystems/Vision/Apriltags/Std Devs/XY Coef", 0.01);
	private static final LoggedTunableNumber thetaStdDevCoef = LoggedTunable.from("Subsystems/Vision/Apriltags/Std Devs/Theta Coef", Double.POSITIVE_INFINITY);

	public ApriltagVision(ApriltagPipeline... pipelines) {
		System.out.println("[Init ApriltagVision] Instantiating ApriltagVision");
		this.pipelines = pipelines;
	}

	public void periodic() {
		LoggedTracer.logEpoch("CommandScheduler Periodic/ApriltagVision/Before");
		final List<VisionObservation> allVisionObservations = new ArrayList<>(this.pipelines.length * 3);
		final Map<Integer, TxTyObservation> allTxTyObservations = new HashMap<>(this.pipelines.length * 3);

		for (final var pipeline : this.pipelines) {
			final var frames = pipeline.getFrames();
			final var loggingKey = "Subsystems/Vision/Apriltags/Results/" + pipeline.name;
			final var tracingKey = "CommandScheduler Periodic/ApriltagVision/Process Results/" + pipeline.name;

			var akitPose3d = new Pose3d[0];
			var akitTargetCorners = new Translation2d[0];

			for (final var frame : frames) {
				final var correctedObservationTimestamp = Math.min(frame.timestamp, Timer.getTimestamp());
				final var usableTags = new ArrayList<FieldTag>(frame.targets.length);

				for (final var target : frame.targets) {
					final var tagID = target.tagID;
					final var tag = FieldConstants.fieldAprilTags.get(tagID);
					if (tag == null) {
						continue;
					}

					usableTags.add(tag);

					final var previousObservation = allTxTyObservations.get(tagID);
					if (previousObservation == null || frame.timestamp > previousObservation.timestamp()) {
						final var translationToTarget = target.bestCameraToTag.getTranslation();
						final var cameraRotation = pipeline.camera.mount.getFieldRelativePoseAtTimestamp(correctedObservationTimestamp).getRotation();
						final var tagRotationRelativeToCamera = tag.getPose().getRotation().relativeTo(cameraRotation);
						final var cameraToTag = new Transform3d(translationToTarget, tagRotationRelativeToCamera);
						final var cameraPose = tag.getPose().transformBy(cameraToTag.inverse());
						final var robotPose = cameraPose.transformBy(pipeline.camera.mount.getRobotRelativeTransformAtTimestamp(correctedObservationTimestamp).inverse());

						allTxTyObservations.put(
							tagID,
							new TxTyObservation(
								correctedObservationTimestamp,
								tagID,
								robotPose.toPose2d()
							)
						);
					}
				}

				Logger.recordOutput(loggingKey + "/Targets/Tag IDs", usableTags.stream().mapToInt(FieldTag::getID).toArray());
				Logger.recordOutput(loggingKey + "/Targets/Tag Poses", usableTags.stream().map(FieldTag::getPose).toArray(Pose3d[]::new));
				akitTargetCorners = Arrays.stream(frame.targets).flatMap((target) -> Arrays.stream(target.corners)).toArray(Translation2d[]::new);

				if (usableTags.isEmpty()) {
					continue;
				}

				// final because averageTagDist mapToDouble needs it
				final Pose3d cameraPose3d;
				final Pose3d robotPose3d;
				final boolean useVisionRotation;

				if (frame.multiTagResult.isPresent()) {
					final var multiTagResult = frame.multiTagResult.get();
					cameraPose3d = new Pose3d(
						multiTagResult.bestTransform.getTranslation(),
						multiTagResult.bestTransform.getRotation()
					);
					robotPose3d = cameraPose3d.transformBy(pipeline.camera.mount.getRobotRelativeTransformAtTimestamp(correctedObservationTimestamp).inverse());
					useVisionRotation = true;
				} else if (usableTags.size() == 1) {
					final var target = frame.targets[0];
					final var tag = FieldConstants.fieldAprilTags.get(target.tagID);
					final var translationToTarget = target.bestCameraToTag.getTranslation();
					final var cameraRotation = pipeline.camera.mount.getFieldRelativePoseAtTimestamp(correctedObservationTimestamp).getRotation();
					final var tagRotationRelativeToCamera = tag.getPose().getRotation().relativeTo(cameraRotation);
					final var cameraToTag = new Transform3d(translationToTarget, tagRotationRelativeToCamera);
					final var cameraPose = tag.getPose().transformBy(cameraToTag.inverse());
					final var robotPose = cameraPose.transformBy(pipeline.camera.mount.getRobotRelativeTransformAtTimestamp(correctedObservationTimestamp).inverse());

					cameraPose3d = cameraPose;
					robotPose3d = robotPose;
					useVisionRotation = false;
				} else {
					Logger.recordOutput(loggingKey + "/Robot pose null", true);
					Logger.recordOutput(loggingKey + "/Camera pose null", true);
					continue;
				}
				Logger.recordOutput(loggingKey + "/Robot pose null", false);
				Logger.recordOutput(loggingKey + "/Camera pose null", false);

				final var robotPose2d = robotPose3d.toPose2d();
				akitPose3d = new Pose3d[] {robotPose3d};
				Logger.recordOutput(loggingKey + "/Poses/Robot2d", robotPose2d);
				// Logger.recordOutput(loggingKey + "/Poses/Robot3d", robotPose3d);
				Logger.recordOutput(loggingKey + "/Poses/Camera3d", cameraPose3d);

				// Filtering
				final var inField = ApriltagVisionConstants.acceptableFieldBox.withinBounds(robotPose2d.getTranslation());
				final var closeToFloor = MathUtil.isNear(0.0, robotPose3d.getZ(), ApriltagVision.zTolerance.get().in(Meters));
				final var closeToGyro = robotPose2d.getRotation().minus(PoseEstimation.getInstance().getEstimatedGlobalPose().getRotation()).getCos() > Math.cos(gyroTolerance.get().in(Radians));
				final var gyroFilter = closeToGyro || usableTags.size() >= 2;

				Logger.recordOutput(loggingKey + "/Filtering/In Field", inField);
				Logger.recordOutput(loggingKey + "/Filtering/Close to Floor", closeToFloor);
				Logger.recordOutput(loggingKey + "/Filtering/Close to Gyro", gyroFilter);

				if (
					!inField
					|| !closeToFloor
					|| !gyroFilter
				) {
					continue;
				}

				// Std Devs
				var totalTagDistance = 0.0;
				for (final var tag : usableTags) {
					totalTagDistance += tag.getPose().getTranslation().getDistance(cameraPose3d.getTranslation());
				}
				final var averageTagDistance = totalTagDistance / usableTags.size();
				Logger.recordOutput(loggingKey + "/Std Devs/Average Distance", averageTagDistance);

				final var xyStdDev =
					xyStdDevCoef.get()
					* Math.pow(averageTagDistance, 1.2)
					/ Math.pow(usableTags.size(), 2.0)
					* pipeline.pipelineStdScale
				;
				final var thetaStdDev =
					(useVisionRotation) ? (
						thetaStdDevCoef.get()
						* Math.pow(averageTagDistance, 1.2)
						/ Math.pow(usableTags.size(), 2.0)
						* pipeline.pipelineStdScale
					) : (
						Double.POSITIVE_INFINITY
					)
				;
				Logger.recordOutput(loggingKey + "/Std Devs/XY", xyStdDev);
				Logger.recordOutput(loggingKey + "/Std Devs/Theta", thetaStdDev);

				allVisionObservations.add(new VisionObservation(
					frame.timestamp,
					robotPose2d,
					VecBuilder.fill(xyStdDev, xyStdDev, thetaStdDev)
				));
			}
			Logger.recordOutput(loggingKey + "/Poses/Robot3d", akitPose3d);
			Logger.recordOutput(loggingKey + "/Targets/Target Corners", akitTargetCorners);
			Logger.recordOutput(loggingKey + "/Frame Count", frames.length);

			LoggedTracer.logEpoch(tracingKey);
		}

		LoggedTracer.logEpoch("CommandScheduler Periodic/ApriltagVision/Process Results");

		allVisionObservations.stream()
			.sorted(Comparator.comparingDouble(VisionObservation::timestamp))
			.forEachOrdered(PoseEstimation.getInstance()::addVisionObservation)
		;
		allTxTyObservations.values().stream()
			.forEachOrdered(PoseEstimation.getInstance()::addTxTyObservation)
		;

		LoggedTracer.logEpoch("CommandScheduler Periodic/ApriltagVision/Send Observations");
		LoggedTracer.logEpoch("CommandScheduler Periodic/ApriltagVision");
	}
}

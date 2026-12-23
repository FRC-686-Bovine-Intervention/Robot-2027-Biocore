package first.robot.subsystems.vision.cameras;

import java.util.Optional;

import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.IntegerSubscriber;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;

import first.robot.constants.FieldConstants;

public class CameraIOLimelight implements CameraIO {
	private final IntegerSubscriber heartbeatSubsciber;
	private final DoubleArraySubscriber botPoseSubscriber;

	private long prevHeartbeat = 0;
	private final Debouncer connectionDebouncer = new Debouncer(0.5, DebounceType.FALLING);

	public CameraIOLimelight(String name) {
		final var table = NetworkTableInstance.getDefault().getTable(name);
		this.heartbeatSubsciber = table.getIntegerTopic("hb").subscribe(0);
		this.botPoseSubscriber = table.getDoubleArrayTopic("botpose_wpiblue").subscribe(null, PubSubOption.KEEP_DUPLICATES);
	}

	@Override
	public void updateInputs(CameraIOInputs inputs) {
		var heartbeat = this.heartbeatSubsciber.get();
		inputs.isConnected = this.connectionDebouncer.calculate(heartbeat != this.prevHeartbeat);

		final var botPoses = this.botPoseSubscriber.readQueue();

		final var frameCount = botPoses.length;

		inputs.frames = new CameraFrame[frameCount];

		for (int i = 0; i < frameCount; i++) {
			final var botPose = botPoses[i];

			final var dataArray = botPose.value;

			final MultiTagResult multiTagResult;

			final var tagCount = (int) dataArray[7];
			final var latencyMS = dataArray[6];
			final var cameraTransform = getTransformFromArray(dataArray);

			if (tagCount > 1) {
				multiTagResult = new MultiTagResult(
					new int[0],
					cameraTransform,
					-1.0,
					cameraTransform,
					-1.0,
					-1.0
				);
			} else {
				multiTagResult = null;
			}

			final CameraTarget[] cameraTargets = new CameraTarget[tagCount];

			for (int j = 0; j < tagCount; j++) {
				final var baseIndex = 11 + (j * 7);
				final var fiducialID = (int) dataArray[baseIndex + 0];
				final var ambiguity = dataArray[baseIndex + 6];

				final var fieldToTag = FieldConstants.fieldAprilTags.get(fiducialID).getPose();
				final var fieldToCamera = cameraTransform;

				final var cameraToTag = fieldToCamera.inverse().plus(fieldToTag.minus(Pose3d.ZERO));

				cameraTargets[j] = new CameraTarget(
					fiducialID,
					-1,
					-7.0,
					-7.0,
					-7.0,
					-7.0,
					cameraToTag,
					cameraToTag,
					ambiguity,
					new Translation2d[0]
				);
			}

			final var ntPublishNS = botPose.timestamp;
			final var timestampSecs = (ntPublishNS / 1e6) - (latencyMS / 1e3);

			inputs.frames[i] = new CameraFrame(
				timestampSecs,
				0,
				cameraTargets,
				Optional.ofNullable(multiTagResult)
			);
		}

		this.prevHeartbeat = heartbeat;
	}

	private static Transform3d getTransformFromArray(double[] array) {
		return new Transform3d(
			new Translation3d(
				array[0],
				array[1],
				array[2]
			),
			new Rotation3d(
				UnitConversions.degreesToRadians(array[3]),
				UnitConversions.degreesToRadians(array[4]),
				UnitConversions.degreesToRadians(array[5])
			)
		);
	}
}

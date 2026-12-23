package first.robot.subsystems.vision.cameras;

public class CameraIOPhoton implements CameraIO {
	// private final PhotonCamera photonCam;
	private int waitForPipelineIndex = 0;
	private boolean waitForPipeline = false;

	public CameraIOPhoton(String name) {
		// this.photonCam = new PhotonCamera(name);
	}

	@Override
	public void updateInputs(CameraIOInputs inputs) {
		// inputs.isConnected = this.photonCam.isConnected();
		// final var selectedPipeline = this.photonCam.getPipelineIndex();
		// final var results = this.photonCam.getAllUnreadResults();
		// if (this.waitForPipeline && this.waitForPipelineIndex == selectedPipeline) {
		// 	this.waitForPipeline = false;
		// 	inputs.frames = new CameraFrame[0];
		// } else {
		// 	inputs.frames = new CameraFrame[results.size()];
		// 	for (int i = 0; i < inputs.frames.length; i++) {
		// 		final var result = results.get(i);
		// 		final var timestamp = result.getTimestampSeconds();
		// 		final var targets = new CameraTarget[result.getTargets().size()];
		// 		for (int j = 0; j < targets.length; j++) {
		// 			final var target = result.getTargets().get(j);
		// 			final var tagID = target.getFiducialId();
		// 			final var objectClassID = target.getDetectedObjectClassID();
		// 			final var objectConfidence = target.getDetectedObjectConfidence();
		// 			final var yawRads = UnitConversions.degreesToRadians(target.getYaw());
		// 			final var pitchRads = UnitConversions.degreesToRadians(target.getPitch());
		// 			final var skewRads = UnitConversions.degreesToRadians(target.getSkew());
		// 			final var bestCameraToTag = target.getBestCameraToTarget();
		// 			final var altCameraToTag = target.getAlternateCameraToTarget();
		// 			final var poseAmbiguity = target.getPoseAmbiguity();
		// 			final var corners = new Translation2d[target.getDetectedCorners().size()];
		// 			for (int k = 0; k < corners.length; k++) {
		// 				final var corner = target.getDetectedCorners().get(k);
		// 				corners[k] = new Translation2d(corner.x, corner.y);
		// 			}
		// 			targets[j] = new CameraTarget(
		// 				tagID,
		// 				objectClassID,
		// 				objectConfidence,
		// 				yawRads,
		// 				pitchRads,
		// 				skewRads,
		// 				bestCameraToTag,
		// 				altCameraToTag,
		// 				poseAmbiguity,
		// 				corners
		// 			);
		// 		}
		// 		final Optional<MultiTagResult> multiTagResult;
		// 		if (result.multitagResult.isPresent()) {
		// 			final var multi = result.multitagResult.get();
		// 			final var tagIDs = new int[multi.fiducialIDsUsed.size()];
		// 			for (int j = 0; j < tagIDs.length; j++) {
		// 				tagIDs[j] = multi.fiducialIDsUsed.get(j);
		// 			}
		// 			multiTagResult = Optional.of(new MultiTagResult(
		// 				tagIDs,
		// 				multi.estimatedPose.best,
		// 				multi.estimatedPose.altReprojErr,
		// 				multi.estimatedPose.alt,
		// 				multi.estimatedPose.altReprojErr,
		// 				multi.estimatedPose.ambiguity
		// 			));
		// 		} else {
		// 			multiTagResult = Optional.empty();
		// 		}
		// 		return new CameraFrame(timestamp, selectedPipeline, targets, multiTagResult);
		// 	}
		// }
	}

	@Override
	public void setPipeline(int pipelineIndex) {
		// this.photonCam.setPipelineIndex(pipelineIndex);
		if (pipelineIndex != this.waitForPipelineIndex) {
			this.waitForPipeline = true;
			this.waitForPipelineIndex = pipelineIndex;
		}
	}

	@Override
	public void setDriverMode(boolean driverMode) {
		// this.photonCam.setDriverMode(driverMode);
	}
}

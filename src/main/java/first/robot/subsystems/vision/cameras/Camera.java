package first.robot.subsystems.vision.cameras;

import java.util.Arrays;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.util.Alert;
import org.wpilib.util.function.BooleanConsumer;

import first.robot.subsystems.vision.cameras.CameraIO.CameraFrame;
import first.robot.subsystems.vision.cameras.CameraIO.CameraIOInputs;
import first.util.LoggedTracer;
import first.util.robotSkeleton.CameraMount;

public class Camera implements Mechanism {
	private final CameraIO io;
	private final CameraIOInputs inputs;
	private final String name;
	private final String mechanismName;
	private final Alert disconnectedAlert;
	private final BooleanConsumer connectionCallback;
	public final CameraMount mount;

	public Camera(CameraIO io, String name, Transform3d cameraBase, BooleanConsumer connectionCallback) {
		this.io = io;
		this.inputs = new CameraIOInputs();
		this.name = name;
		this.mechanismName = "Camera/" + this.name;
		this.mount = new CameraMount(cameraBase);
		this.disconnectedAlert = new Alert("Camera \"" + this.name + "\" is not connected", Alert.Level.HIGH);
		this.connectionCallback = connectionCallback;
	}

	public void periodic() {
		LoggedTracer.logEpoch("CommandScheduler Periodic/Subsystem/Cameras/" + this.name + "/Before");
		this.io.updateInputs(this.inputs);
		LoggedTracer.logEpoch("CommandScheduler Periodic/Subsystem/Cameras/" + this.name + "/Update Inputs");
		Logger.processInputs("Inputs/Cameras/" + this.name, this.inputs);
		LoggedTracer.logEpoch("CommandScheduler Periodic/Subsystem/Cameras/" + this.name + "/Process Inputs");

		this.disconnectedAlert.set(!this.inputs.isConnected);
		this.connectionCallback.accept(this.inputs.isConnected);
		LoggedTracer.logEpoch("CommandScheduler Periodic/Subsystem/Cameras/" + this.name + "/Connection Callback");
		LoggedTracer.logEpoch("CommandScheduler Periodic/Subsystem/Cameras/" + this.name);
	}

	public CameraFrame[] getPipelineFrames(int pipelineIndex) {
		return Arrays.stream(this.inputs.frames)
			.filter((frame) -> frame.pipelineIndex == pipelineIndex)
			.toArray(CameraFrame[]::new)
		;
	}

	public Command setPipelineIndex(int pipelineIndex) {
		return Command
			.requiring(this)
			.executing((co) -> {
				this.io.setPipeline(pipelineIndex);
				co.park();
			})
			.named("Pipeline " + pipelineIndex)
		;
	}

	@Override
	public String toString() {
		return this.name;
	}

	@Override
	public String getName() {
		return this.mechanismName;
	}

	@Override
	public boolean controllableDuringDisabled() {
		return true;
	}
}

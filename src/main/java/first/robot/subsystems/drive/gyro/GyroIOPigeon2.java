package first.robot.subsystems.drive.gyro;

import static org.wpilib.units.Units.Degrees;

import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.units.measure.AngularVelocity;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;

import first.robot.constants.HardwareDevices;
import first.robot.constants.RobotConstants;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.drive.odometry.OdometryThread;
import first.robot.subsystems.drive.odometry.OdometryThread.Buffer;

/** IO implementation for Pigeon2 */
public class GyroIOPigeon2 implements GyroIO {
	private final Pigeon2 pigeon = HardwareDevices.pigeonID.pigeon2();

	private final BaseStatusSignal[] refreshSignals;
	private final BaseStatusSignal[] connectedSignals;
	private final StatusSignal<Double> quatWSignal;
	private final StatusSignal<Double> quatXSignal;
	private final StatusSignal<Double> quatYSignal;
	private final StatusSignal<Double> quatZSignal;
	private final StatusSignal<AngularVelocity> yawVelocitySignal;
	private final StatusSignal<AngularVelocity> pitchVelocitySignal;
	private final StatusSignal<AngularVelocity> rollVelocitySignal;

	private final Buffer<Rotation3d> quatBuffer;

	public GyroIOPigeon2() {
		var config = new Pigeon2Configuration();
		config.MountPose
			.withMountPoseYaw(Degrees.of(-90.15314483642578))
			.withMountPosePitch(Degrees.of(-0.11097421497106552))
			.withMountPoseRoll(Degrees.of(0.1227304651069641))
		;
		this.pigeon.getConfigurator().apply(config);

		this.quatWSignal = this.pigeon.getQuatW();
		this.quatXSignal = this.pigeon.getQuatX();
		this.quatYSignal = this.pigeon.getQuatY();
		this.quatZSignal = this.pigeon.getQuatZ();
		this.yawVelocitySignal = this.pigeon.getAngularVelocityZWorld();
		this.pitchVelocitySignal = this.pigeon.getAngularVelocityYWorld();
		this.rollVelocitySignal = this.pigeon.getAngularVelocityXWorld();

		this.refreshSignals = new BaseStatusSignal[] {
			this.yawVelocitySignal,
			this.pitchVelocitySignal,
			this.rollVelocitySignal,
		};
		this.connectedSignals = new BaseStatusSignal[] {
			this.quatWSignal,
			this.quatXSignal,
			this.quatYSignal,
			this.quatZSignal,
			this.yawVelocitySignal,
			this.pitchVelocitySignal,
			this.rollVelocitySignal,
		};

		BaseStatusSignal.setUpdateFrequencyForAll(
			DriveConstants.odometryLoopFrequency,
			this.quatWSignal,
			this.quatXSignal,
			this.quatYSignal,
			this.quatZSignal
		);
		BaseStatusSignal.setUpdateFrequencyForAll(
			RobotConstants.rioUpdateFrequency,
			this.yawVelocitySignal,
			this.pitchVelocitySignal,
			this.rollVelocitySignal
		);

		this.quatBuffer = OdometryThread.getInstance().registerPhoenixComboSignal(
			(array) -> new Rotation3d(
				new Quaternion(
					array[0],
					array[1],
					array[2],
					array[3]
				)
			),
			Rotation3d[]::new,
			this.quatWSignal,
			this.quatXSignal,
			this.quatYSignal,
			this.quatZSignal
		);
	}

	@Override
	public void updateInputs(GyroIOInputs inputs) {
		BaseStatusSignal.refreshAll(this.refreshSignals);
		inputs.connected = BaseStatusSignal.isAllGood(this.connectedSignals);

		inputs.odometrySampleCount = this.quatBuffer.getSize();
		System.arraycopy(this.quatBuffer.getInternalBuffer(), 0, inputs.odometryGyroRotation, 0, inputs.odometrySampleCount);
		this.quatBuffer.clear();

		inputs.yawVelocityRadsPerSec = UnitConversions.degreesToRadians(this.yawVelocitySignal.getValueAsDouble());
		inputs.pitchVelocityRadsPerSec = UnitConversions.degreesToRadians(this.pitchVelocitySignal.getValueAsDouble());
		inputs.rollVelocityRadsPerSec = UnitConversions.degreesToRadians(this.rollVelocitySignal.getValueAsDouble());
	}

	@Override
	public void resetYawRads(double yawRads) {
		this.pigeon.setYaw(UnitConversions.radiansToDegrees(yawRads));
	}
}

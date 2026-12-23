package first.robot.subsystems.drive.modules;

import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;

import first.robot.subsystems.drive.DriveConstants.ModuleConstants;

public class ModuleIOSim extends ModuleIOKraken {
	private final DCMotor driveMotorModel = DCMotor.getKrakenX60(1);
	private final DCMotor azimuthMotorModel = DCMotor.getKrakenX44(1);

	// private final DCMotorSim driveSim = new DCMotorSim(
	// 	LinearSystemId.createDCMotorSystem(this.driveMotorModel, 0.0025, DriveConstants.driveMotorToWheelRatio.reductionUnsigned()),
	// 	this.driveMotorModel
	// );
	// private final DCMotorSim azimuthSim = new DCMotorSim(
	// 	LinearSystemId.createDCMotorSystem(this.azimuthMotorModel, 0.0004, DriveConstants.azimuthMotorToCarriageRatio.reductionUnsigned()),
	// 	this.azimuthMotorModel
	// );

	private final Angle encoderZeroOffset;

	public ModuleIOSim(ModuleConstants moduleConstants) {
		super(moduleConstants);
		this.encoderZeroOffset = moduleConstants.encoderZeroOffset;
	}

	@Override
	public void updateInputs(ModuleIOInputs inputs) {
		final var driveSimState = this.driveMotor.getSimState();
		final var azimuthMotorSimState = this.azimuthMotor.getSimState();
		final var azimuthEncoderSimState = this.azimuthEncoder.getSimState();

		// this.driveSim.setInputVoltage(driveSimState.getMotorVoltage());
		// this.azimuthSim.setInputVoltage(azimuthMotorSimState.getMotorVoltage());

		// this.driveSim.update(RobotConstants.rioUpdatePeriodSecs);
		// this.azimuthSim.update(RobotConstants.rioUpdatePeriodSecs);

		// final var wheelAngle = this.driveSim.getAngularPosition();
		// final var wheelVelocity = this.driveSim.getAngularVelocity();
		// driveSimState.setRawRotorPosition(DriveConstants.driveMotorToWheelRatio.inverse().applyUnsigned(wheelAngle));
		// driveSimState.setRotorVelocity(DriveConstants.driveMotorToWheelRatio.inverse().applyUnsigned(wheelVelocity));
		driveSimState.setSupplyVoltage(12.0 - driveSimState.getSupplyCurrent() * 0.002);

		// final var carriageAngle = this.azimuthSim.getAngularPosition();
		// final var carriageVelocity = this.azimuthSim.getAngularVelocity();
		// azimuthEncoderSimState.setRawPosition(DriveConstants.azimuthEncoderToCarriageRatio.inverse().applyUnsigned(carriageAngle.minus(this.encoderZeroOffset)));
		// azimuthEncoderSimState.setVelocity(DriveConstants.azimuthEncoderToCarriageRatio.inverse().applyUnsigned(carriageVelocity));

		// azimuthMotorSimState.setRawRotorPosition(DriveConstants.azimuthMotorToCarriageRatio.inverse().applyUnsigned(carriageAngle));
		// azimuthMotorSimState.setRotorVelocity(DriveConstants.azimuthEncoderToCarriageRatio.inverse().applyUnsigned(carriageVelocity));

		azimuthMotorSimState.setSupplyVoltage(12.0 - azimuthMotorSimState.getSupplyCurrent() * 0.002);

		super.updateInputs(inputs);

		inputs.odometryDriveRads = new double[] {inputs.driveMotor.encoder.getPositionRads()};
		inputs.odometryAzimuthRads = new double[] {inputs.azimuthEncoder.getPositionRads()};
	}
}

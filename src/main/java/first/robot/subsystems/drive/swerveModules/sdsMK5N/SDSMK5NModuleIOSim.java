package first.robot.subsystems.drive.swerveModules.sdsMK5N;

import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.units.measure.Angle;

import first.robot.constants.RobotConstants;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.drive.swerveModules.sdsMK5N.SDSMK5NModuleConstants.SDSMK5NModuleConfig;

public class SDSMK5NModuleIOSim extends SDSMK5NModuleIOKraken {
	private final DCMotor driveMotorModel = DCMotor.getKrakenX60(1);
	private final DCMotor azimuthMotorModel = DCMotor.getKrakenX44(1);

	private final DCMotorSim driveSim = new DCMotorSim(
		Models.angularPositionFromPhysicalConstants(this.driveMotorModel, 0.0025, DriveConstants.driveMotorToWheelRatio.reductionUnsigned()),
		this.driveMotorModel
	);
	private final DCMotorSim azimuthSim = new DCMotorSim(
		Models.angularPositionFromPhysicalConstants(this.azimuthMotorModel, 0.0004, DriveConstants.azimuthMotorToTurretRatio.reductionUnsigned()),
		this.azimuthMotorModel
	);

	private final Angle encoderZeroOffset;

	public SDSMK5NModuleIOSim(SDSMK5NModuleConfig moduleConstants) {
		super(moduleConstants);
		this.encoderZeroOffset = moduleConstants.encoderZeroOffset();
	}

	@Override
	public void updateInputs(SwerveModuleIOInputs inputs) {
		final var driveSimState = this.driveMotor.getSimState();
		final var azimuthMotorSimState = this.azimuthMotor.getSimState();
		final var azimuthEncoderSimState = this.azimuthEncoder.getSimState();

		this.driveSim.setInputVoltage(driveSimState.getMotorVoltage());
		this.azimuthSim.setInputVoltage(azimuthMotorSimState.getMotorVoltage());

		this.driveSim.update(RobotConstants.rioUpdatePeriodSecs);
		this.azimuthSim.update(RobotConstants.rioUpdatePeriodSecs);

		final var wheelAngle = Radians.of(this.driveSim.getAngularPosition());
		final var wheelVelocity = RadiansPerSecond.of(this.driveSim.getAngularVelocity());
		driveSimState.setRawRotorPosition(DriveConstants.driveMotorToWheelRatio.inverse().applyUnsigned(wheelAngle));
		driveSimState.setRotorVelocity(DriveConstants.driveMotorToWheelRatio.inverse().applyUnsigned(wheelVelocity));
		driveSimState.setSupplyVoltage(12.0 - driveSimState.getSupplyCurrent() * 0.002);

		final var turretAngle = Radians.of(this.azimuthSim.getAngularPosition());
		final var turretVelocity = RadiansPerSecond.of(this.azimuthSim.getAngularVelocity());
		azimuthEncoderSimState.setRawPosition(DriveConstants.azimuthEncoderToTurretRatio.inverse().applyUnsigned(turretAngle.minus(this.encoderZeroOffset)));
		azimuthEncoderSimState.setVelocity(DriveConstants.azimuthEncoderToTurretRatio.inverse().applyUnsigned(turretVelocity));

		azimuthMotorSimState.setRawRotorPosition(DriveConstants.azimuthMotorToTurretRatio.inverse().applyUnsigned(turretAngle));
		azimuthMotorSimState.setRotorVelocity(DriveConstants.azimuthEncoderToTurretRatio.inverse().applyUnsigned(turretVelocity));

		azimuthMotorSimState.setSupplyVoltage(12.0 - azimuthMotorSimState.getSupplyCurrent() * 0.002);

		super.updateInputs(inputs);

		inputs.odometryDriveRads = new double[] {inputs.driveMotor.encoder.getPositionRads()};
		inputs.odometryAzimuthRads = new double[] {inputs.azimuthEncoder.getPositionRads()};
	}
}

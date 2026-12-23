package first.robot.subsystems.drive.commands;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Volts;

import java.util.Set;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Timer;
import org.wpilib.units.VelocityUnit;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Velocity;
import org.wpilib.units.measure.Voltage;

import first.robot.PoseEstimation;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.DriveConstants;
import first.util.loggerUtil.tunables.LoggedTunable;

public class WheelRadiusCalibration implements Command {
	private final Set<Mechanism> requirements;

	private final Drive drive;
	private final Timer totalTimer = new Timer();
	private final Voltage maxVoltage;
	private final Velocity<VoltageUnit> voltageRampRate;
	private final double[] initialPositionRads = new double[DriveConstants.swerveModuleConfigs.length];

	private static final VelocityUnit<VoltageUnit> VOLTAGE_RAMP_UNIT = Volts.per(Second);
	public static final LoggedTunable<Velocity<VoltageUnit>> VOLTAGE_RAMP_RATE = LoggedTunable.from("Drive/Wheel Calibration/Voltage Ramp Rate", VOLTAGE_RAMP_UNIT::of, 2);
	public static final LoggedTunable<Voltage> MAX_VOLTAGE = LoggedTunable.from("Drive/Wheel Calibration/Max Voltage", Volts::of, 6);

	public WheelRadiusCalibration(Drive drive, Velocity<VoltageUnit> voltageRampRate, Voltage maxVoltage) {
		this.drive = drive;
		this.requirements = Set.of(this.drive.translationSubsystem, this.drive.rotationalSubsystem);
		this.voltageRampRate = voltageRampRate;
		this.maxVoltage = maxVoltage;
	}

	@Override
	public String name() {
		return "Wheel Calibration";
	}

	@Override
	public Set<Mechanism> requirements() {
		return this.requirements;
	}

	@Override
	public void run(Coroutine coroutine) {
		this.totalTimer.restart();
		var prevYawRads = PoseEstimation.getInstance().getEstimatedGlobalPose().getRotation().getRadians();
		var totalYawRads = 0.0;
		for (int i = 0; i < DriveConstants.swerveModuleConfigs.length; i++) {
			this.initialPositionRads[i] = this.drive.modules[i].getWheelAngularPositionRads();
		}

		while (true) {
			final var yawRads = PoseEstimation.getInstance().getEstimatedGlobalPose().getRotation().getRadians();
			final var yawDiff = yawRads - prevYawRads;
			final var wrappedDiff = MathUtil.angleModulus(yawDiff);
			totalYawRads += wrappedDiff;

			prevYawRads = yawRads;

			var averageWheelTravelRads = 0.0;
			for (int i = 0; i < DriveConstants.swerveModuleConfigs.length; i++) {
				averageWheelTravelRads += this.drive.modules[i].getWheelAngularPositionRads() - this.initialPositionRads[i];
			}

			averageWheelTravelRads /= DriveConstants.swerveModuleConfigs.length;

			final var expectedWheelTravelMeters = DriveConstants.driveBaseRadius.in(Meters) * totalYawRads;

			final var averageWheelRadiusMeters = expectedWheelTravelMeters / averageWheelTravelRads;

			Logger.recordOutput("Drive/Wheel Calibration/Total Yaw", totalYawRads, Radians);
			Logger.recordOutput("Drive/Wheel Calibration/Average Wheel Travel", averageWheelTravelRads, Radians);
			Logger.recordOutput("Drive/Wheel Calibration/Expected Wheel Travel", expectedWheelTravelMeters, Meters);
			Logger.recordOutput("Drive/Wheel Calibration/Average Wheel Radius", averageWheelRadiusMeters, Meters);

			final var volts = Math.min(this.voltageRampRate.in(VOLTAGE_RAMP_UNIT) * this.totalTimer.get(), this.maxVoltage.in(Volts));
			for (final var module : this.drive.modules) {
				module.runVolts(volts, module.config.positiveRotVec());
			}

			coroutine.yield();
		}
	}

	@Override
	public void onExit() {
		this.totalTimer.stop();
		this.drive.stop();
	}
}

package first.util.hardwareID.can;

import org.wpilib.hardware.pneumatic.PneumaticsModuleType;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANdi;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.TalonFXS;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.util.hardwareID.PnuematicsControl;

public class CANDeviceSystemCore implements CANDevicePhoenix6Support, CANDeviceRevSupport {
	public final CANBusSystemCore bus;
	public final int id;

	private CANDeviceSystemCore(CANBusSystemCore bus, int id) {
		this.bus = bus;
		this.id = id;
	}

	public static CANDeviceSystemCore id(int id, CANBusSystemCore bus) {
		return new CANDeviceSystemCore(bus, id);
	}

	// CTRE
	// | Phoenix 6
	@Override
	public TalonFX talonFX() {
		return new TalonFX(this.id, this.bus.phoenix6CanBus);
	}
	@Override
	public TalonFXS talonFXS() {
		return new TalonFXS(this.id, this.bus.phoenix6CanBus);
	}
	@Override
	public CANcoder cancoder() {
		return new CANcoder(this.id, this.bus.phoenix6CanBus);
	}
	@Override
	public Pigeon2 pigeon2() {
		return new Pigeon2(this.id, this.bus.phoenix6CanBus);
	}
	@Override
	public CANdi candi() {
		return new CANdi(this.id, this.bus.phoenix6CanBus);
	}
	public PnuematicsControl pneumaticsControlModule() {
		return pnuematicsControl(PneumaticsModuleType.CTRE_PCM);
	}
	// REV
	@Override
	public SparkMax sparkMax(MotorType motorType) {
		return new SparkMax(this.bus.canPort, this.id, motorType);
	}
	@Override
	public SparkFlex sparkFlex(MotorType motorType) {
		return new SparkFlex(this.bus.canPort, this.id, motorType);
	}
	public PnuematicsControl pneumaticHub() {
		return pnuematicsControl(PneumaticsModuleType.REV_PH);
	}
	// Grapple
	// public LaserCan laserCan() {
	// 	return new LaserCan(id);
	// }

	public PnuematicsControl pnuematicsControl(PneumaticsModuleType type) {
		return new PnuematicsControl(this, type);
	}
}

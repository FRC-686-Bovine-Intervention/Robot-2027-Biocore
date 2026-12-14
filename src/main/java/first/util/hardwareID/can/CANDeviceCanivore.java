package first.util.hardwareID.can;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANdi;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.TalonFXS;

public class CANDeviceCanivore {
	public final CANBusCanivore bus;
	public final int id;

	private CANDeviceCanivore(CANBusCanivore bus, int id) {
		this.bus = bus;
		this.id = id;
	}

	public static CANDeviceCanivore id(int id, CANBusCanivore bus) {
		return new CANDeviceCanivore(bus, id);
	}

	// CTRE
	// | Phoenix 6
	public TalonFX talonFX() {
		return new TalonFX(this.id, this.bus.phoenix6CanBus);
	}
	public TalonFXS talonFXS() {
		return new TalonFXS(this.id, this.bus.phoenix6CanBus);
	}
	public CANcoder cancoder() {
		return new CANcoder(this.id, this.bus.phoenix6CanBus);
	}
	public Pigeon2 pigeon2() {
		return new Pigeon2(this.id, this.bus.phoenix6CanBus);
	}
	public CANdi candi() {
		return new CANdi(this.id, this.bus.phoenix6CanBus);
	}
}

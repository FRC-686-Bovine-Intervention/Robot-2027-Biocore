package first.util.hardwareID.can;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANdi;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.TalonFXS;

public class CANDeviceCanivore implements CANDevicePhoenix6Support {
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
}

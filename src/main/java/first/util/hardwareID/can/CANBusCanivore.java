package first.util.hardwareID.can;

import com.ctre.phoenix6.CANBus;

public class CANBusCanivore {
	public final String name;
	public final CANBus phoenix6CanBus;

	private CANBusCanivore(String name) {
		this.name = name;
		this.phoenix6CanBus = new CANBus(name);
	}

	public static CANBusCanivore name(String name) {
		return new CANBusCanivore(name);
	}

	public CANDeviceCanivore id(int id) {
		return CANDeviceCanivore.id(id, this);
	}
}

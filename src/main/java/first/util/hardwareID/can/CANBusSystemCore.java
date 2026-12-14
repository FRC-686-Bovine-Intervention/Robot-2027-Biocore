package first.util.hardwareID.can;

import org.wpilib.hardware.bus.CANPort;

import com.ctre.phoenix6.CANBus;

public class CANBusSystemCore {
	public final CANPort canPort;
	public final CANBus phoenix6CanBus;

	private CANBusSystemCore(CANPort canPort) {
		this.canPort = canPort;
		this.phoenix6CanBus = new CANBus(canPort);
	}

	public static CANBusSystemCore canPort(CANPort canPort) {
		return new CANBusSystemCore(canPort);
	}

	public CANDeviceSystemCore id(int id) {
		return CANDeviceSystemCore.id(id, this);
	}
}

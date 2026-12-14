package first.util.hardwareID;

import org.wpilib.hardware.pneumatic.DoubleSolenoid;
import org.wpilib.hardware.pneumatic.PneumaticsModuleType;
import org.wpilib.hardware.pneumatic.Solenoid;

import first.util.hardwareID.can.CANDeviceSystemCore;

public class PnuematicsControl {
	public final CANDeviceSystemCore canDevice;
	public final PneumaticsModuleType type;

	public PnuematicsControl(CANDeviceSystemCore canDevice, PneumaticsModuleType type) {
		this.canDevice = canDevice;
		this.type = type;
	}

	public SolenoidPort solenoidPort(int port) {
		return new SolenoidPort(this, port);
	}

	public DoubleSolenoidPorts doubleSolenoidPort(int forwardPort, int backwardPort) {
		return new DoubleSolenoidPorts(this, forwardPort, backwardPort);
	}

	public static class SolenoidPort {
		public final PnuematicsControl device;
		public final int port;

		private SolenoidPort(PnuematicsControl device, int port) {
			this.device = device;
			this.port = port;
		}

		public Solenoid solenoid() {
			return new Solenoid(
				this.device.canDevice.bus.canPort,
				this.device.canDevice.id,
				this.device.type,
				this.port
			);
		}
	}

	public static class DoubleSolenoidPorts {
		public final PnuematicsControl device;
		public final int forwardPort;
		public final int reversePort;

		private DoubleSolenoidPorts(PnuematicsControl device, int forwardPort, int reversePort) {
			this.device = device;
			this.forwardPort = forwardPort;
			this.reversePort = reversePort;
		}

		public DoubleSolenoid doubleSolenoid() {
			return new DoubleSolenoid(
				this.device.canDevice.bus.canPort,
				this.device.canDevice.id,
				this.device.type,
				this.forwardPort,
				this.reversePort
			);
		}
	}
}

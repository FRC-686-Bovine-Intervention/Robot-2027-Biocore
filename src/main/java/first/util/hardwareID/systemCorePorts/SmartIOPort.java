package first.util.hardwareID.systemCorePorts;

import org.wpilib.hardware.discrete.AnalogInput;
import org.wpilib.hardware.discrete.DigitalInput;
import org.wpilib.hardware.discrete.DigitalOutput;
import org.wpilib.hardware.discrete.PWM;
import org.wpilib.hardware.led.AddressableLED;

public class SmartIOPort {
	public final int portID;

	private SmartIOPort(int portID) {
		this.portID = portID;
	}

	public static SmartIOPort port(int portID) {
		return new SmartIOPort(portID);
	}

	// DIO
	public DigitalInput digitalInput() {
		return new DigitalInput(this.portID);
	}
	public DigitalOutput digitalOutput() {
		return new DigitalOutput(this.portID);
	}

	// AIO
	public AnalogInput analogInput() {
		return new AnalogInput(this.portID);
	}

	// PWM
	public PWM pwm() {
		return new PWM(this.portID);
	}
	public AddressableLED addressableLED() {
		return new AddressableLED(this.portID);
	}
}

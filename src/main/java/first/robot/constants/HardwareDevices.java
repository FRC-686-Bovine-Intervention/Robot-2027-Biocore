package first.robot.constants;

import org.wpilib.hardware.bus.CANPort;

import first.util.hardwareID.can.CANBusSystemCore;
import first.util.hardwareID.can.CANDeviceSystemCore;
import first.util.hardwareID.systemCorePorts.SmartIOPort;

public class HardwareDevices {
	public static final CANBusSystemCore sc0 = CANBusSystemCore.canPort(CANPort.CAN_S0);

	// Drive
	public static final CANDeviceSystemCore pigeonID =                    sc0.id(0);
	// | Front Left
	public static final CANDeviceSystemCore frontLeftDriveMotorID =       sc0.id(0);
	public static final CANDeviceSystemCore frontLeftAzimuthMotorID =     sc0.id(1);
	public static final CANDeviceSystemCore frontLeftAzimuthEncoderID =   sc0.id(0);
	// | Front Right
	public static final CANDeviceSystemCore frontRightDriveMotorID =      sc0.id(2);
	public static final CANDeviceSystemCore frontRightAzimuthMotorID =    sc0.id(3);
	public static final CANDeviceSystemCore frontRightAzimuthEncoderID =  sc0.id(2);
	// | Back Left
	public static final CANDeviceSystemCore backLeftDriveMotorID =        sc0.id(4);
	public static final CANDeviceSystemCore backLeftAzimuthMotorID =      sc0.id(5);
	public static final CANDeviceSystemCore backLeftAzimuthEncoderID =    sc0.id(4);
	// | Back Right
	public static final CANDeviceSystemCore backRightDriveMotorID =       sc0.id(6);
	public static final CANDeviceSystemCore backRightAzimuthMotorID =     sc0.id(7);
	public static final CANDeviceSystemCore backRightAzimuthEncoderID =   sc0.id(6);

	// SystemCore
	public static final SmartIOPort ledPort = SmartIOPort.port(0);
}

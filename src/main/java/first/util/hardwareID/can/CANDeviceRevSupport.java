package first.util.hardwareID.can;

import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

public interface CANDeviceRevSupport {
	public SparkMax sparkMax(MotorType motorType);
	public SparkFlex sparkFlex(MotorType motorType);
}

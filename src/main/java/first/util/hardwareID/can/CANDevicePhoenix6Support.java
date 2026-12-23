package first.util.hardwareID.can;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANdi;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.TalonFXS;

public interface CANDevicePhoenix6Support {
	public TalonFX talonFX();
	public TalonFXS talonFXS();
	public CANcoder cancoder();
	public Pigeon2 pigeon2();
	public CANdi candi();
}

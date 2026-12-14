package first.util.controllers;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.GenericHID.RumbleType;

import first.util.controllers.Joystick.Axis;

public class XboxController {
	public final org.wpilib.driverstation.XboxController hid;
	public final Joystick leftStick;
	public final Joystick rightStick;

	public final Axis leftTrigger;
	public final Axis rightTrigger;

	public final RumbleMechanism leftRumble;
	public final RumbleMechanism rightRumble;

	public XboxController(int port, String name) {
		this.hid = new org.wpilib.driverstation.XboxController(port);

		this.leftStick = Joystick.fromAxisSuppliers(this.hid::getLeftX, this.hid::getLeftY).invertY();
		this.rightStick = Joystick.fromAxisSuppliers(this.hid::getRightX, this.hid::getRightY).invertY();

		this.leftTrigger = new Axis(this.hid::getLeftTrigger);
		this.rightTrigger = new Axis(this.hid::getRightTrigger);

		this.leftRumble = new RumbleMechanism(name + "/Rumble/Left") {
			@Override
			public void setRumble(double rumble) {
				hid.setRumble(RumbleType.LEFT_RUMBLE, rumble);
			}
		};
		this.rightRumble = new RumbleMechanism(name + "/Rumble/Right") {
			@Override
			public void setRumble(double rumble) {
				hid.setRumble(RumbleType.RIGHT_RUMBLE, rumble);
			}
		};
	}

	public Trigger a()                {return new Trigger(Scheduler.getDefault(), Scheduler.getDefault().getDefaultEventLoop(), this.hid::getAButton);}
	public Trigger b()                {return new Trigger(Scheduler.getDefault(), Scheduler.getDefault().getDefaultEventLoop(), this.hid::getBButton);}
	public Trigger x()                {return new Trigger(Scheduler.getDefault(), Scheduler.getDefault().getDefaultEventLoop(), this.hid::getXButton);}
	public Trigger y()                {return new Trigger(Scheduler.getDefault(), Scheduler.getDefault().getDefaultEventLoop(), this.hid::getYButton);}
	public Trigger leftBumper()       {return new Trigger(Scheduler.getDefault(), Scheduler.getDefault().getDefaultEventLoop(), this.hid::getLeftBumperButton);}
	public Trigger rightBumper()      {return new Trigger(Scheduler.getDefault(), Scheduler.getDefault().getDefaultEventLoop(), this.hid::getRightBumperButton);}
	public Trigger start()            {return new Trigger(Scheduler.getDefault(), Scheduler.getDefault().getDefaultEventLoop(), this.hid::getMenuButton);}
	public Trigger back()             {return new Trigger(Scheduler.getDefault(), Scheduler.getDefault().getDefaultEventLoop(), this.hid::getViewButton);}
	public Trigger leftStickButton()  {return new Trigger(Scheduler.getDefault(), Scheduler.getDefault().getDefaultEventLoop(), this.hid::getLeftStickButton);}
	public Trigger rightStickButton() {return new Trigger(Scheduler.getDefault(), Scheduler.getDefault().getDefaultEventLoop(), this.hid::getRightStickButton);}
	public Trigger dpadUp()           {return new Trigger(Scheduler.getDefault(), Scheduler.getDefault().getDefaultEventLoop(), this.hid::getDpadUpButton);}
	public Trigger dpadLeft()         {return new Trigger(Scheduler.getDefault(), Scheduler.getDefault().getDefaultEventLoop(), this.hid::getDpadLeftButton);}
	public Trigger dpadDown()         {return new Trigger(Scheduler.getDefault(), Scheduler.getDefault().getDefaultEventLoop(), this.hid::getDpadDownButton);}
	public Trigger dpadRight()        {return new Trigger(Scheduler.getDefault(), Scheduler.getDefault().getDefaultEventLoop(), this.hid::getDpadRightButton);}

	public boolean isConnected() {
		return this.hid.isConnected();
	}
}

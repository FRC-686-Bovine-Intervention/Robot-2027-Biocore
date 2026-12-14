package first.util.controllers;

import org.wpilib.command3.Mechanism;

public abstract class RumbleMechanism implements Mechanism {
	private final String name;

	public RumbleMechanism(String name) {
		this.name = name;
	}

	public abstract void setRumble(double rumble);

	@Override
	public String getName() {
		return this.name;
	}

	@Override
	public boolean controllableDuringDisabled() {
		return true;
	}
}

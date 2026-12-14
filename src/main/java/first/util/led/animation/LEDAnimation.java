package first.util.led.animation;

import org.wpilib.command3.Command;

public abstract class LEDAnimation {
	public boolean flag;

	public void setFlag(boolean flag) {
		this.flag = flag;
	}
	public Command setFlagCommand(String name) {
		return Command
			.noRequirements((co) -> {
				this.setFlag(true);
				co.waitUntil(() -> !this.flag);
				this.setFlag(false);
			})
			.named(name)
		;
	}

	public void applyIfFlagged() {
		if (this.flag) {
			this.apply();
		}
	}
	public abstract void apply();
}

package first.robot.auto;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Timer;

import first.robot.dashboard.Environment;
import first.robot.subsystems.leds.Leds;

public class AutoManager {
	private final AutoSelector selector;

	private Command autonomousCommand;
	// private final SuppliedEdgeDetector autoEnabled = new SuppliedEdgeDetector(DriverStation::isAutonomousEnabled);

	public AutoManager(AutoSelector selector) {
		this.selector = selector;
	}

	public void periodic() {
		// autoEnabled.update();
		// if(autoEnabled.risingEdge()) {
		//     autonomousCommand = selector.getSelectedAutoCommand();
		//     if(autonomousCommand != null) {
		//         autonomousCommand.schedule();
		//     }
		// }
		// if(autoEnabled.fallingEdge() && autonomousCommand != null) {
		//     autonomousCommand.cancel();
		// }
	}

	public void startAuto() {
		autonomousCommand = selector.getSelectedAutoCommand();
		if (autonomousCommand != null) {
			Scheduler.getDefault().schedule(autonomousCommand);
		}
	}

	public void endAuto() {
		if (autonomousCommand != null) {
			Scheduler.getDefault().cancel(autonomousCommand);
		}
	}

	public final Timer autoTimer = new Timer();

	public Command generateAutoCommand(AutoRoutine routine, double initialDelaySeconds) {
		final var autoCommand = routine.generateCommand();

		final var autoDelayCommand = Command
			.noRequirements((co) -> {
				Leds.getInstance().autonomousDelayingAnimation.setFlag(true);
				while (this.autoTimer.hasElapsed(initialDelaySeconds)) {
					Leds.getInstance().autonomousDelayingAnimation.setPos(
						MathUtil.inverseLerp(
							0.0,
							initialDelaySeconds,
							this.autoTimer.get()
						)
					);
					co.yield();
				}
				Leds.getInstance().autonomousDelayingAnimation.setFlag(false);
			})
			.whenCanceled(() -> {
				Leds.getInstance().autonomousDelayingAnimation.setFlag(false);
			})
			.named(String.format("Auto Delay %.2f seconds", initialDelaySeconds))
		;

		final var autoRunningCommand = Command
			.noRequirements((co) -> {
				Leds.getInstance().autonomousRunningAnimation.setFlag(true);
				co.await(autoCommand);
				System.out.println(String.format("[AutoManager] Autonomous finished in %.2f seconds", this.autoTimer.get()));
				Leds.getInstance().autonomousRunningAnimation.setFlag(false);
			})
			.whenCanceled(() -> {
				Leds.getInstance().autonomousRunningAnimation.setFlag(false);
				System.out.println(String.format("[AutoManager] Autonomous interrupted after %.2f seconds", this.autoTimer.get()));
			})
			.named("Auto Running")
		;

		final var autoFinishedCommand = Command
			.noRequirements((co) -> {
				final var autoFinishTime = this.autoTimer.get();

				final var overrun = autoFinishTime > AutoConstants.allottedAutoTime.in(Seconds);

				if (!overrun) {
					Leds.getInstance().autonomousFinishedAnimation.setFlag(true);
					while (this.autoTimer.hasElapsed(AutoConstants.allottedAutoTime.in(Seconds))) {
						Leds.getInstance().autonomousFinishedAnimation.setPos(
							MathUtil.inverseLerp(
								AutoConstants.allottedAutoTime.in(Seconds),
								autoFinishTime,
								this.autoTimer.get()
							)
						);
						co.yield();
					}
					Leds.getInstance().autonomousFinishedAnimation.setFlag(false);
				} else {
					System.out.println(String.format("[AutoManager] Autonomous overran the allotted %.1f seconds!", AutoConstants.allottedAutoTime.in(Seconds)));
					if (!Environment.isCompetition()) {
						Leds.getInstance().autonomousOverrunAnimation.setFlag(true);
						co.wait(AutoConstants.overrunAnimationTime);
						Leds.getInstance().autonomousOverrunAnimation.setFlag(false);
					}
				}
			})
			.whenCanceled(() -> {
				Leds.getInstance().autonomousFinishedAnimation.setFlag(false);
				Leds.getInstance().autonomousOverrunAnimation.setFlag(false);
			})
			.named("Auto Finished")
		;

		final var autoDisabledCommand = Command
			.noRequirements((co) -> {
				Leds.getInstance().autonomousFinishedAnimation.setFlag(true);
				while (this.autoTimer.hasElapsed(AutoConstants.allottedAutoTime.in(Seconds) + AutoConstants.disabledTime.in(Seconds))) {
					Leds.getInstance().autonomousFinishedAnimation.setPos(
						MathUtil.inverseLerp(
							AutoConstants.allottedAutoTime.in(Seconds),
							AutoConstants.allottedAutoTime.in(Seconds) + AutoConstants.disabledTime.in(Seconds),
							this.autoTimer.get()
						)
					);
					co.yield();
				}
				Leds.getInstance().autonomousFinishedAnimation.setFlag(false);
			})
			.whenCanceled(() -> {
				Leds.getInstance().autonomousFinishedAnimation.setFlag(false);
			})
			.named("Auto Disabled")
		;

		return Command
			.noRequirements((co) -> {
				this.autoTimer.restart();

				co.await(autoDelayCommand);

				co.await(autoRunningCommand);

				co.await(autoFinishedCommand);

				co.await(autoDisabledCommand);

				this.autoTimer.stop();
			})
			.whenCanceled(() -> {
				this.autoTimer.stop();
			})
			.named("AUTO Wrapper" + routine.name)
		;
	}
}

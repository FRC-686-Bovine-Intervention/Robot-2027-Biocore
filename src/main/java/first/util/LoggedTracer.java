package first.util;

import java.util.Arrays;

import org.littletonrobotics.junction.Logger;
import org.wpilib.system.Timer;

public class LoggedTracer {
	private static final boolean enabled = false;

	private static double[] startTimes = new double[1];

	public static void reset() {
		if (!LoggedTracer.enabled) { return; }
		final var now = Timer.getMonotonicTimestamp();
		Arrays.fill(LoggedTracer.startTimes, now);
	}

	public static void resetFor(String epochName) {
		if (!LoggedTracer.enabled) { return; }
		final var now = Timer.getMonotonicTimestamp();
		final var epochPath = epochName.split("/");
		for (int i = epochPath.length - 1; i < LoggedTracer.startTimes.length; i++) {
			LoggedTracer.startTimes[i] = now;
		}
	}

	public static void logEpoch(String epochName) {
		if (!LoggedTracer.enabled) { return; }
		final var now = Timer.getMonotonicTimestamp();
		final var epochPath = epochName.split("/");

		if (epochPath.length > startTimes.length) {
			final var newArray = Arrays.copyOf(startTimes, epochPath.length);
			for (int i = LoggedTracer.startTimes.length; i < newArray.length; i++) {
				newArray[i] = LoggedTracer.startTimes[LoggedTracer.startTimes.length - 1];
			}
			LoggedTracer.startTimes = newArray;
		}

		final var lastTime = LoggedTracer.startTimes[epochPath.length - 1];
		for (int i = epochPath.length - 1; i < LoggedTracer.startTimes.length; i++) {
			LoggedTracer.startTimes[i] = now;
		}

		Logger.recordOutput("LoggedTracer/" + epochName, (now - lastTime) * 1000.0);
	}
}

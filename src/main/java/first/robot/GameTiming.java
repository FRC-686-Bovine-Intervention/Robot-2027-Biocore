package first.robot;

import static org.wpilib.units.Units.Seconds;

import java.util.Optional;

import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Timer;

import first.robot.auto.AutoConstants;
import first.util.signalUtil.EdgeDetector;

public class GameTiming {
	public static final EdgeDetector autonomousEdgeDetector = new EdgeDetector();
	public static final EdgeDetector teleopEdgeDetector = new EdgeDetector();

	public static final MatchTimeEstimatedEvent autonomousStart = new MatchTimeEstimatedEvent(20.0);
	public static final MeasuredEvent autonomousEnd = new MeasuredEvent(autonomousStart, AutoConstants.allottedAutoTime.in(Seconds));
	public static final MatchTimeEstimatedEvent teleopStart = new MatchTimeEstimatedEvent(140.0, autonomousEnd, AutoConstants.disabledTime.in(Seconds));
	public static final DerivedEvent endgameStart = new DerivedEvent(teleopStart, 110.0);
	public static final MeasuredEvent teleopEnd = new MeasuredEvent(teleopStart, 140.0);

	public static void periodic() {
		GameTiming.autonomousEdgeDetector.update(RobotState.isAutonomousEnabled());
		GameTiming.teleopEdgeDetector.update(RobotState.isTeleopEnabled());

		GameTiming.autonomousStart.update(
			GameTiming.autonomousEdgeDetector.risingEdge(),
			GameTiming.autonomousEdgeDetector.getValue(),
			Timer.getTimestamp(),
			MatchState.getMatchTime()
		);
		GameTiming.teleopStart.update(
			GameTiming.teleopEdgeDetector.risingEdge(),
			GameTiming.teleopEdgeDetector.getValue(),
			Timer.getTimestamp(),
			MatchState.getMatchTime()
		);

		if (GameTiming.autonomousEdgeDetector.fallingEdge()) {
			GameTiming.autonomousEnd.measure(Timer.getTimestamp());
		}
		if (GameTiming.teleopEdgeDetector.fallingEdge()) {
			GameTiming.teleopEnd.measure(Timer.getTimestamp());
		}

		Logger.recordOutput("GameTiming/Autonomous Start/Measured", GameTiming.autonomousStart.isMeasured());
		Logger.recordOutput("GameTiming/Autonomous Start/Estimated", GameTiming.autonomousStart.isEstimated());
		Logger.recordOutput("GameTiming/Autonomous Start/Timestamp", GameTiming.autonomousStart.getTimestampSecs(), Seconds);
		Logger.recordOutput("GameTiming/Autonomous Start/Time Elapsed Since", GameTiming.autonomousStart.getSecondsElapsedSince(), Seconds);
		Logger.recordOutput("GameTiming/Autonomous Start/Time Until", GameTiming.autonomousStart.getSecondsUntil(), Seconds);

		Logger.recordOutput("GameTiming/Autonomous End/Measured", GameTiming.autonomousEnd.isMeasured());
		Logger.recordOutput("GameTiming/Autonomous End/Timestamp", GameTiming.autonomousEnd.getTimestampSecs(), Seconds);
		Logger.recordOutput("GameTiming/Autonomous End/Time Elapsed Since", GameTiming.autonomousEnd.getSecondsElapsedSince(), Seconds);
		Logger.recordOutput("GameTiming/Autonomous End/Time Until", GameTiming.autonomousEnd.getSecondsUntil(), Seconds);

		Logger.recordOutput("GameTiming/Teleop Start/Measured", GameTiming.teleopStart.isMeasured());
		Logger.recordOutput("GameTiming/Teleop Start/Estimated", GameTiming.teleopStart.isEstimated());
		Logger.recordOutput("GameTiming/Teleop Start/Timestamp", GameTiming.teleopStart.getTimestampSecs(), Seconds);
		Logger.recordOutput("GameTiming/Teleop Start/Time Elapsed Since", GameTiming.teleopStart.getSecondsElapsedSince(), Seconds);
		Logger.recordOutput("GameTiming/Teleop Start/Time Until", GameTiming.teleopStart.getSecondsUntil(), Seconds);

		Logger.recordOutput("GameTiming/Teleop End/Measured", GameTiming.teleopEnd.isMeasured());
		Logger.recordOutput("GameTiming/Teleop End/Timestamp", GameTiming.teleopEnd.getTimestampSecs(), Seconds);
		Logger.recordOutput("GameTiming/Teleop End/Time Elapsed Since", GameTiming.teleopEnd.getSecondsElapsedSince(), Seconds);
		Logger.recordOutput("GameTiming/Teleop End/Time Until", GameTiming.teleopEnd.getSecondsUntil(), Seconds);
	}

	public static interface Event {
		public double getTimestampSecs();

		public default double getSecondsElapsedSince() {
			return Timer.getTimestamp() - this.getTimestampSecs();
		}
		public default double getSecondsUntil() {
			return this.getTimestampSecs() - Timer.getTimestamp();
		}
	}

	public static class DerivedEvent implements Event {
		private final Event parent;
		private final double offsetSecs;

		public DerivedEvent(Event parent, double offsetSecs) {
			this.parent = parent;
			this.offsetSecs = offsetSecs;
		}

		@Override
		public double getTimestampSecs() {
			return this.parent.getTimestampSecs() + this.offsetSecs;
		}
	}

	public static class MeasuredEvent implements Event {
		private final Optional<DerivedEvent> derivedParent;

		private double timestampSecs;
		private boolean measured;

		public MeasuredEvent() {
			this.derivedParent = Optional.empty();
		}
		public MeasuredEvent(Event parent, double offsetSecs) {
			this.derivedParent = Optional.of(new DerivedEvent(parent, offsetSecs));
		}

		public void measure(double timestampSecs) {
			this.timestampSecs = timestampSecs;
			this.measured = true;
		}

		public void reset() {
			this.measured = false;
		}

		public boolean isMeasured() {
			return this.measured;
		}

		@Override
		public double getTimestampSecs() {
			if (this.isMeasured()) {
				return this.timestampSecs;
			} else if (this.derivedParent.isPresent()) {
				return this.derivedParent.get().getTimestampSecs();
			} else {
				return Double.NaN;
			}
		}
	}

	public static class MatchTimeEstimatedEvent implements Event {
		private final MeasuredEvent measuredEvent;
		private final double startingMatchTimeSecs;

		private double estimatedTimestampSecs;
		private boolean estimated;

		private double prevMatchTimeLeftSecs;

		public MatchTimeEstimatedEvent(double startingMatchTimeSecs) {
			this.startingMatchTimeSecs = startingMatchTimeSecs;
			this.measuredEvent = new MeasuredEvent();
		}
		public MatchTimeEstimatedEvent(double startingMatchTimeSecs, Event parent, double offsetSecs) {
			this.startingMatchTimeSecs = startingMatchTimeSecs;
			this.measuredEvent = new MeasuredEvent(parent, offsetSecs);
		}

		public void update(boolean modeRisingEdge, boolean modeEnabled, double timestampSecs, double matchTimeLeftSecs) {
			final var currentEstimatedTimestamp = timestampSecs + matchTimeLeftSecs - this.startingMatchTimeSecs;

			if (modeRisingEdge) {
				if (matchTimeLeftSecs == -1 || matchTimeLeftSecs >= this.startingMatchTimeSecs - 1.0) {
					this.measuredEvent.measure(timestampSecs);
				} else {
					this.estimatedTimestampSecs = currentEstimatedTimestamp;
					this.estimated = true;
				}
			}

			if (modeEnabled && matchTimeLeftSecs >= 0.0) {
				if (matchTimeLeftSecs != this.prevMatchTimeLeftSecs) {
					this.estimatedTimestampSecs = MathUtil.lerp(
						this.estimatedTimestampSecs,
						currentEstimatedTimestamp,
						0.1
					);
				}
			}

			this.prevMatchTimeLeftSecs = matchTimeLeftSecs;
		}

		public void reset() {
			this.measuredEvent.reset();
			this.estimated = false;
		}

		public boolean isMeasured() {
			return this.measuredEvent.isMeasured();
		}

		public boolean isEstimated() {
			return this.estimated;
		}

		@Override
		public double getTimestampSecs() {
			if (this.isMeasured()) {
				return this.measuredEvent.getTimestampSecs();
			} else if (this.estimated) {
				return this.estimatedTimestampSecs;
			} else {
				return this.measuredEvent.getTimestampSecs();
			}
		}
	}
}

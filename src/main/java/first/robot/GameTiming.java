package first.robot;

import static org.wpilib.units.Units.Seconds;

import java.util.Optional;

import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Timer;

import first.robot.auto.AutoConstants;
import first.util.signalUtil.EdgeDetector;

public class GameTiming {
	public static final MatchTimeEstimatedEvent autonomousStart = new MatchTimeEstimatedEvent(20.0);
	public static final MeasurableEvent autonomousEnd = new MeasurableEvent(autonomousStart, AutoConstants.allottedAutoTime.in(Seconds));
	public static final MatchTimeEstimatedEvent teleopStart = new MatchTimeEstimatedEvent(140.0, autonomousEnd, AutoConstants.disabledTime.in(Seconds));
	public static final DerivedEvent endgameStart = new DerivedEvent(teleopStart, 110.0);
	public static final MeasurableEvent teleopEnd = new MeasurableEvent(teleopStart, 140.0);
	
	public static final DerivedEvent shift1Start = new DerivedEvent(teleopStart, 10.0);
	public static final DerivedEvent shift2Start = new DerivedEvent(shift1Start, 25.0);
	public static final DerivedEvent shift3Start = new DerivedEvent(shift2Start, 25.0);
	public static final DerivedEvent shift4Start = new DerivedEvent(shift3Start, 25.0);

	public static enum HubShift {
		Transition(teleopStart, shift1Start),
		Shift1(shift1Start, shift2Start),
		Shift2(shift2Start, shift3Start),
		Shift3(shift3Start, shift4Start),
		Shift4(shift4Start, endgameStart),
		Endgame(endgameStart, teleopEnd),
		;
		public final Event start;
		public final Event end;
		public final DerivedEvent hubCountingEnd;
		HubShift(Event start, Event end) {
			this.start = start;
			this.end = end;
			this.hubCountingEnd = new DerivedEvent(this.end, 3.0);
		}

		public HubShift next() {
			return switch (this) {
				case Transition -> Shift1;
				case Shift1 -> Shift2;
				case Shift2 -> Shift3;
				case Shift3 -> Shift4;
				case Shift4 -> Endgame;
				case Endgame -> null;
			};
		}
	}
	
	public static void periodic() {
		GameTiming.autonomousStart.update(RobotState.isAutonomousEnabled(), Timer.getTimestamp(), MatchState.getMatchTime());
		GameTiming.teleopStart.update(RobotState.isTeleopEnabled(), Timer.getTimestamp(), MatchState.getMatchTime());
		if (GameTiming.autonomousStart.modeEnabledEdgeDetector.fallingEdge()) {
			autonomousEnd.measure(Timer.getTimestamp());
		}
		if (GameTiming.teleopStart.modeEnabledEdgeDetector.fallingEdge()) {
			teleopEnd.measure(Timer.getTimestamp());
		}
	}

	public static interface Event {
		public double getSecondsElapsedSince();
		public double getSecondsUntil();
	}

	public static class MeasurableEvent implements Event {
		private double timestampSecs;
		private boolean measured;
		private final Optional<DerivedEvent> derivedParent;

		public MeasurableEvent() {
			this.derivedParent = Optional.empty();
		}
		public MeasurableEvent(Event parent, double offsetSecs) {
			this.derivedParent = Optional.of(new DerivedEvent(parent, offsetSecs));
		}

		public void measure(double timestampSecs) {
			this.timestampSecs = timestampSecs;
			this.measured = true;
		}

		public boolean isMeasured() {
			return this.measured;
		}

		@Override
		public double getSecondsElapsedSince() {
			if (this.measured) {
				return Timer.getTimestamp() - this.timestampSecs;
			} else if (this.derivedParent.isPresent()) {
				return this.derivedParent.get().getSecondsElapsedSince();
			} else {
				return Double.NaN;
			}
		}

		@Override
		public double getSecondsUntil() {
			if (this.measured) {
				return this.timestampSecs - Timer.getTimestamp();
			} else if (this.derivedParent.isPresent()) {
				return this.derivedParent.get().getSecondsUntil();
			} else {
				return Double.NaN;
			}
		}
	}

	public static class MatchTimeEstimatedEvent implements Event {
		private final double startingMatchTimeSecs;

		public final EdgeDetector modeEnabledEdgeDetector = new EdgeDetector();

		private final MeasurableEvent measurableEvent;

		private double prevMatchTimeLeftSecs;
		private double estimatedTimestampSecs;
		private boolean estimated;

		public MatchTimeEstimatedEvent(double startingMatchTimeSecs) {
			this.startingMatchTimeSecs = startingMatchTimeSecs;
			this.measurableEvent = new MeasurableEvent();
		}
		public MatchTimeEstimatedEvent(double startingMatchTimeSecs, Event parent, double offsetSecs) {
			this.startingMatchTimeSecs = startingMatchTimeSecs;
			this.measurableEvent = new MeasurableEvent(parent, offsetSecs);
		}

		public void update(boolean modeEnabled, double timestampSecs, double matchTimeLeftSecs) {
			final var currentEstimatedTimestamp = timestampSecs + matchTimeLeftSecs - this.startingMatchTimeSecs;
			this.modeEnabledEdgeDetector.update(modeEnabled);
			if (this.modeEnabledEdgeDetector.risingEdge()) {
				if (matchTimeLeftSecs == -1 || matchTimeLeftSecs >= this.startingMatchTimeSecs - 1.0) {
					this.measurableEvent.measure(timestampSecs);
				} else {
					this.estimatedTimestampSecs = currentEstimatedTimestamp;
					this.estimated = true;
				}
			}
			if (modeEnabled && matchTimeLeftSecs >= 0.0) {
				if (matchTimeLeftSecs != this.prevMatchTimeLeftSecs) {
					this.estimatedTimestampSecs = MathUtil.lerp(this.estimatedTimestampSecs, matchTimeLeftSecs, 0.1);
				}
			}
			this.prevMatchTimeLeftSecs = matchTimeLeftSecs;
		}

		@Override
		public double getSecondsElapsedSince() {
			if (this.measurableEvent.isMeasured()) {
				return this.measurableEvent.getSecondsElapsedSince();
			} else if (this.derivedParent.isPresent()) {
				return this.derivedParent.get().getSecondsElapsedSince();
			} else {
				return this.measurableEvent.getSecondsElapsedSince();
			}
		}

		@Override
		public double getSecondsUntil() {
			if (this.measurableEvent.isMeasured()) {
				return this.measurableEvent.getSecondsUntil();
			} else if (this.derivedParent.isPresent()) {
				return this.derivedParent.get().getSecondsElapsedSince();
			} else {
				return this.measurableEvent.getSecondsUntil();
			}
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
		public double getSecondsElapsedSince() {
			return this.parent.getSecondsElapsedSince() - this.offsetSecs;
		}

		@Override
		public double getSecondsUntil() {
			return this.parent.getSecondsUntil() + this.offsetSecs;
		}
	}
}

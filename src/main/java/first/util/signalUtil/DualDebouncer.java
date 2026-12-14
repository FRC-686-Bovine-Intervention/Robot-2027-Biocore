package first.util.signalUtil;

import org.wpilib.system.Timer;

public class DualDebouncer {
	private final double risingPeriodSecs;
	private final double fallingPeriodSecs;

	private final EdgeDetector signal;
	private boolean latch;
	private double lastEdgeTimestamp;

	public DualDebouncer(double risingPeriodSecs, double fallingPeriodSecs, boolean initialValue) {
		this.risingPeriodSecs = risingPeriodSecs;
		this.fallingPeriodSecs = fallingPeriodSecs;
		this.signal = new EdgeDetector(initialValue);
		this.latch = initialValue;
		this.lastEdgeTimestamp = Timer.getTimestamp();
	}

	public void reset(boolean value) {
		this.signal.reset(value);
		this.latch = value;
		this.lastEdgeTimestamp = Timer.getTimestamp();
	}

	public boolean calculate(boolean value) {
		this.signal.update(value);
		if (this.latch == false) {
			if (this.signal.getValue() == true) {
				if (this.signal.risingEdge()) {
					this.lastEdgeTimestamp = Timer.getTimestamp();
				}
				if (Timer.getTimestamp() - this.lastEdgeTimestamp >= this.risingPeriodSecs) {
					this.latch = true;
				}
			}
		} else {
			if (this.signal.getValue() == false) {
				if (this.signal.fallingEdge()) {
					this.lastEdgeTimestamp = Timer.getTimestamp();
				}
				if (Timer.getTimestamp() - this.lastEdgeTimestamp >= this.fallingPeriodSecs) {
					this.latch = false;
				}
			}
		}

		return this.latch;
	}
}

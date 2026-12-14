package first.util.signalUtil;

public class EdgeDetector {
	private boolean prevVal;
	private boolean risingEdge;
	private boolean fallingEdge;

	public EdgeDetector() {
		this(false);
	}
	public EdgeDetector(boolean startingValue) {
		this.prevVal = startingValue;
	}

	public void reset(boolean value) {
		this.prevVal = value;
		this.risingEdge = false;
		this.fallingEdge = false;
	}

	public void update(boolean value) {
		this.risingEdge = false;
		this.fallingEdge = false;
		if(value && !this.prevVal) {
			this.risingEdge = true;
		}
		if(!value && prevVal) {
			this.fallingEdge = true;
		}
		this.prevVal = value;
	}

	public boolean getValue() {
		return this.prevVal;
	}
	public boolean risingEdge() {
		return this.risingEdge;
	}
	public boolean fallingEdge() {
		return this.fallingEdge;
	}
	public boolean changed() {
		return this.risingEdge || this.fallingEdge;
	}
}

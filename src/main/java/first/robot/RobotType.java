package first.robot;

public enum RobotType {
	ROBOT_2027_COMP,
	ROBOT_2027_PRAC,
	;
	private static final boolean isReplay = false;
	public static Mode getMode() {
		return Robot.isReal() ? Mode.REAL : (isReplay ? Mode.REPLAY : Mode.SIM);
	}
	public static RobotType getRobot() {
		return getMode().defaultRobotType;
	}

	public static enum Mode {
		REAL    (RobotType.ROBOT_2027_COMP),
		SIM     (RobotType.ROBOT_2027_COMP),
		REPLAY  (RobotType.ROBOT_2027_COMP),
		;
		private final RobotType defaultRobotType;
		Mode(RobotType defaultType) {
			this.defaultRobotType = defaultType;
		}
	}
}

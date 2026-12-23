package first.robot.constants;

import static org.wpilib.units.Units.Hertz;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Pounds;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Frequency;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Time;

import first.robot.Robot;

public final class RobotConstants {
	public static final boolean tuningMode = false;

	public static final Mass            robotWeight = Pounds.of(125.0);
	public static final MomentOfInertia robotMOI    = KilogramSquareMeters.of(6.0);

	public static final Distance frameLength = Inches.of(27.0);
	public static final Distance frameWidth  = Inches.of(27.0);

	public static final Distance centerToFrontFrame = RobotConstants.frameLength.div(2.0);
	public static final Distance centerToSideFrame  = RobotConstants.frameWidth.div(2.0);

	public static final Distance bumperThickness = Inches.of(3.625);

	public static final Distance centerToFrontBumper = RobotConstants.centerToFrontFrame.plus(RobotConstants.bumperThickness);
	public static final Distance centerToSideBumper  = RobotConstants.centerToSideFrame.plus(RobotConstants.bumperThickness);

	public static final Translation2d flBumperCorner = new Translation2d(RobotConstants.centerToFrontBumper,               RobotConstants.centerToSideBumper);
	public static final Translation2d frBumperCorner = new Translation2d(RobotConstants.centerToFrontBumper,               RobotConstants.centerToSideBumper.unaryMinus());
	public static final Translation2d blBumperCorner = new Translation2d(RobotConstants.centerToFrontBumper.unaryMinus(),  RobotConstants.centerToSideBumper);
	public static final Translation2d brBumperCorner = new Translation2d(RobotConstants.centerToFrontBumper.unaryMinus(),  RobotConstants.centerToSideBumper.unaryMinus());

	/**Distance between back bumper and front bumper, aka in the X axis */
	public static final Distance robotLength = RobotConstants.centerToFrontBumper.times(2.0);
	/**Distance between left bumper and right bumper, aka in the Y axis */
	public static final Distance robotWidth  = RobotConstants.centerToSideBumper.times(2.0);

	public static final Distance centerToBumperCorner = Meters.of(Math.hypot(RobotConstants.centerToFrontBumper.in(Meters), RobotConstants.centerToSideBumper.in(Meters)));

	public static final double    rioUpdatePeriodSecs  = Robot.defaultPeriodSecs;
	public static final Time      rioUpdatePeriod      = Seconds.of(RobotConstants.rioUpdatePeriodSecs);
	public static final Frequency rioUpdateFrequency   = RobotConstants.rioUpdatePeriod.asFrequency();
	public static final double    rioUpdateFrequencyHz = RobotConstants.rioUpdateFrequency.in(Hertz);
}

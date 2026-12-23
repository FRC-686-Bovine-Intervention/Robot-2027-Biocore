// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;

import first.robot.dashboard.Environment;
import first.robot.dashboard.Perspective;

public class Robot extends LoggedRobot {
	public Robot() {
		System.out.println("[Init Robot] Recording AdvantageKit Metadata");
		Logger.recordMetadata("Robot", RobotType.getRobot().name());
		Logger.recordMetadata("Mode", RobotType.getMode().name());
		Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
		Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
		Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
		Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
		Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
		Logger.recordMetadata("GitDirty",
			switch (BuildConstants.DIRTY) {
				case 0 -> "All changes committed";
				case 1 -> "Uncomitted changes";
				default -> "Unknown";
			}
		);

		// Set up data receivers & replay source
		System.out.println("[Init Robot] Configuring AdvantageKit for " + RobotType.getMode().name() + " " + RobotType.getRobot().name());
		switch (RobotType.getMode()) {
			// Running on a real robot, log to a USB stick
			case REAL:
				Logger.addDataReceiver(new WPILOGWriter("/media/sda1/"));
				Logger.addDataReceiver(new NT4Publisher());
			break;

			// Running a physics simulator, log to local folder
			case SIM:
				Logger.addDataReceiver(new WPILOGWriter("logs/sim"));
				Logger.addDataReceiver(new NT4Publisher());
			break;

			// Replaying a log, set up replay source
			case REPLAY:
				setUseTiming(false); // Run as fast as possible
				String logPath = LogFileUtil.findReplayLog();
				Logger.setReplaySource(new WPILOGReader(logPath));
				Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
			break;
		}

		System.out.println("[Init Robot] Starting AdvantageKit");
		Logger.start();
	}

	@Override
	public void robotPeriodic() {
		GameTiming.periodic();
		Environment.chooser.periodic();
		Perspective.chooser.periodic();
		Scheduler.getDefault().run();
	}
}

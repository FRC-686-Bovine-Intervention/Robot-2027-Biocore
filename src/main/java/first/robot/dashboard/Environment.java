package first.robot.dashboard;

import java.util.HashMap;
import java.util.Map;
import java.util.function.Supplier;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.driverstation.RobotState;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StringArrayPublisher;
import org.wpilib.networktables.StringEntry;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.util.Alert;

public enum Environment {
	Practice,
	Competition,
	Demo,
	;

	public static Environment getCurrent() {
		return Environment.chooser.selectedValue;
	}

	public static boolean is(Environment other) {
		return Environment.getCurrent().equals(other);
	}
	public static boolean isPractice() {
		return Environment.is(Practice);
	}
	public static boolean isCompetition() {
		return Environment.is(Competition);
	}
	public static boolean isDemo() {
		return Environment.is(Demo);
	}

	public static <T> Supplier<T> switchVar(T prac_comp, T demo) {
		return Environment.switchVar(prac_comp, prac_comp, demo);
	}
	public static <T> Supplier<T> switchVar(T prac, T comp, T demo) {
		return () -> switch(Environment.getCurrent()) {
			case Practice -> prac;
			case Competition -> comp;
			case Demo -> demo;
		};
	}


	public static final EnvironmentChooser chooser = new EnvironmentChooser();

	public static class EnvironmentChooser {
		private static final String key = "Environment";
		private final StringPublisher namePublisher;
		private final StringPublisher typePublisher;
		private final StringArrayPublisher optionsPublisher;
		private final StringPublisher defaultPublisher;
		private final StringPublisher activePublisher;
		private final StringEntry selectedEntry;

		private final Map<String, Environment> map;

		private final Alert fmsCompAlert = new Alert("fmsComp", "FMS detected, Competition Environment selected", Alert.Level.LOW);
		private final Alert fmsNoCompAlert = new Alert("fmsNoComp", "FMS detected but selected Environment is not Competition", Alert.Level.MEDIUM);
		private final Alert demoAlert = new Alert("demo", "Demo Environment selected, Robot functionality restricted", Alert.Level.MEDIUM);

		private String[] ntArray;
		private final LoggableInputs inputs = new LoggableInputs() {
			@Override
			public void toLog(LogTable table) {
				table.put(EnvironmentChooser.key, ntArray);
			}

			@Override
			public void fromLog(LogTable table) {
				ntArray = table.get(EnvironmentChooser.key, ntArray);
			}
		};

		private String selectedName;
		private SelectionPriority selectionPriority;
		private static enum SelectionPriority {
			Default,
			Automatic,
			Manual,
			;
			public boolean overrides(SelectionPriority other) {
				return switch (this) {
					case Default -> switch (other) {
						case Default -> true;
						case Automatic -> false;
						case Manual -> false;
					};
					case Automatic -> switch (other) {
						case Default -> true;
						case Automatic -> true;
						case Manual -> false;
					};
					case Manual -> switch (other) {
						case Default -> true;
						case Automatic -> true;
						case Manual -> true;
					};
				};
			}
		}
		private Environment selectedValue;

		private EnvironmentChooser() {
			final var practiceName = "Practice";
			final var competitionName = "Competition";
			final var demoName = "Demo";

			this.map = new HashMap<>(5);
			this.map.put(practiceName, Environment.Practice);
			this.map.put(competitionName, Environment.Competition);
			this.map.put(demoName, Environment.Demo);

			this.selectedName = practiceName;

			final var table = NetworkTableInstance.getDefault().getTable(EnvironmentChooser.key);
			this.namePublisher = table.getStringTopic(".name").publish();
			this.typePublisher = table.getStringTopic(".type").publish();
			this.optionsPublisher = table.getStringArrayTopic("options").publish();
			this.defaultPublisher = table.getStringTopic("default").publish();
			this.activePublisher = table.getStringTopic("active").publish();
			this.selectedEntry = table.getStringTopic("selected").getEntry(this.selectedName, PubSubOption.EXCLUDE_SELF);

			this.namePublisher.set(EnvironmentChooser.key);
			this.typePublisher.set("String Chooser");

			this.optionsPublisher.set(new String[] {
				practiceName,
				competitionName,
				demoName,
			});

			this.defaultPublisher.set(this.selectedName);
			this.activePublisher.set(this.selectedName);
			this.selectedEntry.set(this.selectedName);

			this.selectionPriority = SelectionPriority.Default;
		}

		public void periodic() {
			this.ntArray = this.selectedEntry.readQueueValues();
			Logger.processInputs("NetworkInputs", this.inputs);

			var changed = false;

			for (final var selected : ntArray) {
				changed |= this.selectedName.equals(selected);
				this.selectedName = selected;
				this.selectionPriority = SelectionPriority.Manual;
			}

			if (SelectionPriority.Automatic.overrides(this.selectionPriority) && RobotState.isFMSAttached() && !this.selectedName.equals("Competition")) {
				changed |= this.selectedName.equals("Competition");
				this.selectedName = "Competition";
				this.selectedEntry.set(this.selectedName);
				this.selectionPriority = SelectionPriority.Automatic;
			}

			if (changed) {
				this.selectedValue = this.map.get(this.selectedName);
				this.activePublisher.set(this.selectedName);
			}

			this.fmsCompAlert.set(RobotState.isFMSAttached() && Environment.isCompetition());
			this.fmsNoCompAlert.set(RobotState.isFMSAttached() && !Environment.isCompetition());
			this.demoAlert.set(Environment.isDemo());
		}
	}
}

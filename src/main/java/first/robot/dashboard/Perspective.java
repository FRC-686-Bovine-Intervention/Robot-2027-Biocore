package first.robot.dashboard;

import java.util.HashMap;
import java.util.Map;
import java.util.function.Supplier;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N2;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StringArrayPublisher;
import org.wpilib.networktables.StringEntry;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.util.Alert;

import first.util.Container;
import first.util.flipping.AllianceFlipped;

public class Perspective {
	private final Rotation2d forwardDirection;
	private final Matrix<N2, N2> perspectiveToField;
	private final Matrix<N2, N2> fieldToPerspective;

	public Perspective(Rotation2d forwardDirection) {
		this.forwardDirection = forwardDirection;
		this.perspectiveToField = this.forwardDirection.toMatrix();
		this.fieldToPerspective = this.perspectiveToField.inv();
	}

	public Rotation2d getForwardDirection() {
		return this.forwardDirection;
	}
	public Matrix<N2, N2> getPerspectiveToField() {
		return this.perspectiveToField;
	}
	public Matrix<N2, N2> getFieldToPerspective() {
		return this.fieldToPerspective;
	}

	public static final Perspective posX = new Perspective(Rotation2d.ZERO);
	public static final Perspective negX = new Perspective(Rotation2d.PI);
	public static final Perspective posY = new Perspective(Rotation2d.CCW_PI_2);
	public static final Perspective negY = new Perspective(Rotation2d.CW_PI_2);

	public static Perspective getCurrent() {
		return Perspective.chooser.selectedValue.inner;
	}

	public static final PerspectiveChooser chooser = new PerspectiveChooser();


	public static class PerspectiveChooser {
		private static final String key = "Perspective/Chooser";
		private final StringPublisher namePublisher;
		private final StringPublisher typePublisher;
		private final StringArrayPublisher optionsPublisher;
		private final StringPublisher defaultPublisher;
		private final StringPublisher activePublisher;
		private final StringEntry selectedEntry;

		private final Map<String, Container<Perspective>> map;

		private final AllianceFlipped<String> alliancePerspectiveName;

		private final Alert compNotAllianceAlert = new Alert("compNotAlliance", "Competition Environment detected, but selected Perspective does not match the Alliance", Alert.Level.MEDIUM);

		private String[] ntArray;
		private final LoggableInputs inputs = new LoggableInputs() {
			@Override
			public void toLog(LogTable table) {
				table.put(PerspectiveChooser.key, ntArray);
			}

			@Override
			public void fromLog(LogTable table) {
				ntArray = table.get(PerspectiveChooser.key, ntArray);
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
		private Container<Perspective> selectedValue;


		private final Supplier<Perspective> customPerspectiveSupplier = new Supplier<>() {
			private final LoggedNetworkNumber customDegrees = new LoggedNetworkNumber("Perspective/Custom", 0.0);

			private Perspective cache;

			private boolean hasChanged() {
				return this.customDegrees.get() != this.cache.getForwardDirection().getDegrees();
			}

			@Override
			public Perspective get() {
				if (this.hasChanged()) {
					this.cache = new Perspective(Rotation2d.fromDegrees(this.customDegrees.getAsDouble()));
				}
				return this.cache;
			}
		};
		private final Container<Perspective> customPerspective;

		private PerspectiveChooser() {
			final var posXName = "Red Alliance (+X)";
			final var negXName = "Blue Alliance (-X)";
			final var posYName = "Red Left (+Y)";
			final var negYName = "Blue Left (-Y)";
			final var customName = "Custom";

			this.alliancePerspectiveName = new AllianceFlipped<>(negXName, posXName);

			this.customPerspective = Container.of(this.customPerspectiveSupplier.get());

			this.map = new HashMap<>(5);
			this.map.put(posXName, Container.of(Perspective.posX));
			this.map.put(negXName, Container.of(Perspective.negX));
			this.map.put(posYName, Container.of(Perspective.posY));
			this.map.put(negYName, Container.of(Perspective.negY));
			this.map.put(customName, this.customPerspective);

			this.selectedName = this.alliancePerspectiveName.getBlue();

			final var table = NetworkTableInstance.getDefault().getTable(PerspectiveChooser.key);
			this.namePublisher = table.getStringTopic(".name").publish();
			this.typePublisher = table.getStringTopic(".type").publish();
			this.optionsPublisher = table.getStringArrayTopic("options").publish();
			this.defaultPublisher = table.getStringTopic("default").publish();
			this.activePublisher = table.getStringTopic("active").publish();
			this.selectedEntry = table.getStringTopic("selected").getEntry(this.selectedName, PubSubOption.EXCLUDE_SELF);

			this.namePublisher.set(PerspectiveChooser.key);
			this.typePublisher.set("String Chooser");

			this.optionsPublisher.set(new String[] {
				posXName,
				negXName,
				posYName,
				negYName,
				customName,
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

			if (SelectionPriority.Automatic.overrides(this.selectionPriority) && Environment.isCompetition() && !this.selectedName.equals(this.alliancePerspectiveName.getOurs())) {
				changed |= this.selectedName.equals(this.alliancePerspectiveName.getOurs());
				this.selectedName = this.alliancePerspectiveName.getOurs();
				this.selectedEntry.set(this.selectedName);
				this.selectionPriority = SelectionPriority.Automatic;
			}

			if (changed) {
				this.selectedValue = this.map.get(this.selectedName);
				this.activePublisher.set(this.selectedName);
			}

			this.compNotAllianceAlert.set(Environment.isCompetition() && !this.selectedName.equals(this.alliancePerspectiveName.getOurs()));

			this.customPerspective.inner = this.customPerspectiveSupplier.get();
		}
	}
}

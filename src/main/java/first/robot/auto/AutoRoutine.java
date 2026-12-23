package first.robot.auto;

import java.util.Comparator;
import java.util.HashMap;
import java.util.List;

import org.wpilib.command3.Command;

public abstract class AutoRoutine {
	public final String name;
	public final List<AutoQuestion<?>> questions;

	public AutoRoutine(String name, List<AutoQuestion<?>> questions) {
		this.name = name;
		this.questions = questions;
	}

	public abstract Command generateCommand();

	public static abstract class AutoQuestion<T> {
		public final String name;
		private Settings<T> settings = null;
		private String response = null;

		public AutoQuestion(String name) {
			this.name = name;
		}

		protected abstract Settings<T> generateSettings();

		public Settings<T> updateSettings() {
			this.settings = this.generateSettings();
			return this.settings;
		}
		public Settings<T> getSettings() {
			return settings;
		}

		public T getResponse() {
			return this.getSettings().map.get(this.response);
		}

		public String setResponse(String newResponse) {
			if (!this.settings.map.containsKey(newResponse)) {
				newResponse = this.settings.defaultOptionKey;
			}
			this.response = newResponse;
			return newResponse;
		}

		public static class Settings<T> {
			public final HashMap<String, ? extends T> map;
			public final String[] optionKeys;
			public final String defaultOptionKey;

			public static <T> Builder<T> builder() {
				return new Builder<>();
			}

			public static <T> Option<T> option(String key, int position, T value) {
				return new Option<>(key, position, value);
			}

			private Settings(HashMap<String, ? extends T> map, String[] optionKeys, String defaultOptionKey) {
				this.map = map;
				this.optionKeys = optionKeys;
				this.defaultOptionKey = defaultOptionKey;
			}

			public static class Option<T> {
				private final String key;
				private final T value;
				private final int position;

				private Option(String key, int position, T value) {
					this.key = key;
					this.position = position;
					this.value = value;
				}
			}

			public static class Builder<T> {
				private final HashMap<String, Option<T>> options = new HashMap<>(8);
				private Option<T> defaultOption = null;

				private Builder() {}

				@SafeVarargs
				public final void addOptions(Option<T>... newOptions) {
					for (final var newOption : newOptions) {
						this.options.put(newOption.key, newOption);
					}
				}
				@SafeVarargs
				public final void removeOptions(Option<? extends T>... removeOptions) {
					for (final var removeOption : removeOptions) {
						this.options.remove(removeOption.key, removeOption);
					}
				}
				public void setDefaultOption(Option<T> option) {
					this.defaultOption = option;
				}

				public Settings<T> build() {
					if (this.options.get(this.defaultOption.key) != this.defaultOption) {
						throw new IllegalArgumentException("Default option is not in options");
					}

					final var optionCount = this.options.size();
					final HashMap<String, T> map = new HashMap<>(optionCount);
					final var optionKeys = new String[optionCount];

					final var iter = this.options.values().stream().sorted(Comparator.comparingInt((option) -> option.position)).iterator();

					for (int i = 0; iter.hasNext(); i++) {
						final var option = iter.next();
						map.put(option.key, option.value);
						optionKeys[i] = option.key;
					}

					return new Settings<>(map, optionKeys, this.defaultOption.key);
				}
			}
		}

		/**
		 * Not actually deprecated, just used to mark testing code that should be replaced later with concrete code
		 */
		@Deprecated(forRemoval = false)
		public static AutoQuestion<Boolean> testBoolean(String name, boolean defaultOption) {
			return new AutoQuestion<Boolean>(name) {
				private final Settings.Option<Boolean> falseOption = Settings.option("False", 0, false);
				private final Settings.Option<Boolean> trueOption = Settings.option("True", 1, true);
				@Override
				protected Settings<Boolean> generateSettings() {
					final Settings.Builder<Boolean> builder = Settings.builder();

					builder.addOptions(this.falseOption, this.trueOption);
					if (defaultOption == false) {
						builder.setDefaultOption(this.falseOption);
					} else {
						builder.setDefaultOption(this.trueOption);
					}

					return builder.build();
				}
			};
		}
	}
}

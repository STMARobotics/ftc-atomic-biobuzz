package org.firstinspires.ftc.teamcode.autokit;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * The things an auto can do besides drive, by name (PathPlanner calls these "named commands"). Register one here
 * and the web editor lists it with a box for each of its parameters, no web code to write.
 *
 *   commands.command("flower", "Flower")
 *           .bool("down", "Down", true)
 *           .instant((robot, args) -> robot.intake.setFlowerWanted(args.bool("down")));
 *
 * instant(...) happens at once, so it can also go on a path event ("when 40 in from the end").
 * runs(...) returns a command that takes a while and the auto waits for it.
 *
 * R is whatever your commands need to get at, usually the robot.
 *
 * Besides what's registered, discover(...) lets the editor offer every subsystem method and Command class
 * of the robot code too, with no registering.
 */
public final class AutoCommands<R> {

    /**
     * One value someone can type in the editor
     */
    public static final class Param {
        final String name, label, type, presetType;
        final Object fallback;

        private Param(String name, String label, String type, Object fallback, String presetType) {
            this.name = name;
            this.label = label;
            this.type = type;
            this.fallback = fallback;
            this.presetType = presetType;
        }

        public static Param number(String name, String label, double fallback) {
            return new Param(name, label, "number", fallback, null);
        }

        public static Param bool(String name, String label, boolean fallback) {
            return new Param(name, label, "bool", fallback, null);
        }

        /**
         * Pick one of the saved presets of this type, like a shot
         */
        public static Param preset(String name, String label, String presetType) {
            return new Param(name, label, "preset", "", presetType);
        }

        JSONObject describe() throws JSONException {
            JSONObject o = new JSONObject().put("name", name).put("label", label).put("type", type)
                    .put("default", fallback);
            if (presetType != null) o.put("presetType", presetType);
            return o;
        }
    }

    public interface Runs<R> {
        Command create(R robot, Args args);
    }

    public interface Instant<R> {
        void run(R robot, Args args);
    }

    public static final class Definition<R> {
        final String name, label;
        final List<Param> params = new ArrayList<>();
        Runs<R> runs;
        Instant<R> instant;
        long estimateMs = 0;

        private Definition(String name, String label) {
            this.name = name;
            this.label = label;
        }

        public Definition<R> number(String name, String label, double fallback) {
            params.add(Param.number(name, label, fallback));
            return this;
        }

        public Definition<R> bool(String name, String label, boolean fallback) {
            params.add(Param.bool(name, label, fallback));
            return this;
        }

        public Definition<R> preset(String name, String label, String presetType) {
            params.add(Param.preset(name, label, presetType));
            return this;
        }

        /**
         * About how long it takes, only used for the editor's time estimate and preview
         */
        public Definition<R> takesAbout(long ms) {
            estimateMs = ms;
            return this;
        }

        public void runs(Runs<R> runs) {
            this.runs = runs;
        }

        public void instant(Instant<R> instant) {
            this.instant = instant;
        }

        boolean isInstant() {
            return instant != null;
        }

        Command create(R robot, Args args) {
            if (instant != null) return new InstantCommand(() -> instant.run(robot, args));
            return runs.create(robot, args);
        }
    }

    private static final class PresetType {
        final String label;
        final List<Param> fields;

        PresetType(String label, List<Param> fields) {
            this.label = label;
            this.fields = fields;
        }
    }

    private final Map<String, Definition<R>> commands = new LinkedHashMap<>();
    private final Map<String, PresetType> presetTypes = new LinkedHashMap<>();
    private final List<Param> settings = new ArrayList<>();

    public Definition<R> command(String name, String label) {
        Definition<R> d = new Definition<>(name, label);
        commands.put(name, d);
        return d;
    }

    /**
     * A named bundle of numbers that autos share, like everything for shooting from one spot. Change it once and
     * every auto using it changes
     */
    public void presetType(String name, String label, Param... fields) {
        presetTypes.put(name, new PresetType(label, Arrays.asList(fields)));
    }

    /**
     * A number that applies to every auto
     */
    public void setting(String name, String label, double fallback) {
        settings.add(Param.number(name, label, fallback));
    }

    Definition<R> get(String name) {
        return commands.get(name);
    }

    /**
     * A setting's value from shared.json, or its default
     */
    public double settingValue(JSONObject shared, String name) {
        for (Param p : settings) {
            if (!p.name.equals(name)) continue;
            JSONObject saved = shared.optJSONObject("settings");
            double fallback = (Double) p.fallback;
            return saved == null ? fallback : saved.optDouble(name, fallback);
        }
        throw new IllegalArgumentException("no setting called " + name);
    }

    private AutoReflect<R> reflect;

    /**
     * Also offer, in the editor, every method of the robot's subsystems (the public fields of the robot that are
     * SolversLib Subsystems) and every Command class under packagePrefix that can be built from them
     *
     * @param robotType the class with the subsystems as public fields
     * @param robotOf   gets that from R
     */
    public AutoCommands<R> discover(Class<?> robotType, java.util.function.Function<R, Object> robotOf,
                                    String packagePrefix) {
        reflect = new AutoReflect<>(robotType, robotOf, packagePrefix);
        return this;
    }

    /**
     * A "call" step: one subsystem method. Null if only checking or if something's wrong
     */
    Command callStep(R robot, JSONObject step, String where, List<String> problems) {
        if (reflect == null) {
            problems.add(where + ": this robot code doesn't allow calling subsystems");
            return null;
        }
        return reflect.call(robot, step, where, problems);
    }

    /**
     * A "run" step: one Command class. Null if only checking or if something's wrong
     */
    Command runStep(R robot, JSONObject step, String where, List<String> problems) {
        if (reflect == null) {
            problems.add(where + ": this robot code doesn't allow running its command classes");
            return null;
        }
        return reflect.run(robot, step, where, problems);
    }

    /**
     * The values for one step: what's typed on the step, defaults for the rest, presets looked up.
     * Anything wrong goes into problems
     */
    Args args(Definition<R> d, JSONObject typed, JSONObject shared, String where, List<String> problems) {
        Map<String, Object> values = new LinkedHashMap<>();
        for (Param p : d.params) {
            boolean has = typed != null && typed.has(p.name);
            if (p.type.equals("number")) {
                double v = has ? typed.optDouble(p.name, Double.NaN) : (Double) p.fallback;
                if (Double.isNaN(v) || Double.isInfinite(v)) {
                    problems.add(where + ": \"" + p.label + "\" isn't a number");
                    v = (Double) p.fallback;
                }
                values.put(p.name, v);
            } else if (p.type.equals("bool")) {
                values.put(p.name, has ? typed.optBoolean(p.name, (Boolean) p.fallback) : (Boolean) p.fallback);
            } else {
                String chosen = has ? typed.optString(p.name, "") : "";
                values.put(p.name, preset(p.presetType, chosen, shared, where, problems));
            }
        }
        return new Args(values);
    }

    private Args preset(String type, String name, JSONObject shared, String where, List<String> problems) {
        PresetType t = presetTypes.get(type);
        JSONObject all = shared.optJSONObject("presets");
        JSONObject ofType = all == null ? null : all.optJSONObject(type);
        JSONObject saved = ofType == null || name.isEmpty() ? null : ofType.optJSONObject(name);
        if (saved == null) {
            problems.add(where + ": " + (name.isEmpty() ? "no " + t.label.toLowerCase() + " picked"
                    : "there's no " + t.label.toLowerCase() + " called \"" + name + "\""));
        }
        Map<String, Object> values = new LinkedHashMap<>();
        for (Param p : t.fields) {
            double fallback = (Double) p.fallback;
            values.put(p.name, saved == null ? fallback : saved.optDouble(p.name, fallback));
        }
        return new Args(values);
    }

    /**
     * Everything the editor needs to know about the commands
     */
    JSONObject describe() throws JSONException {
        JSONArray commandList = new JSONArray();
        for (Definition<R> d : commands.values()) {
            commandList.put(new JSONObject().put("name", d.name).put("label", d.label)
                    .put("instant", d.isInstant()).put("estimateMs", d.estimateMs).put("params", list(d.params)));
        }
        JSONArray types = new JSONArray();
        for (Map.Entry<String, PresetType> e : presetTypes.entrySet()) {
            types.put(new JSONObject().put("name", e.getKey()).put("label", e.getValue().label)
                    .put("fields", list(e.getValue().fields)));
        }
        JSONObject described = new JSONObject().put("commands", commandList).put("presetTypes", types)
                .put("settings", list(settings));
        if (reflect != null) described.put("discovered", reflect.describe());
        return described;
    }

    private static JSONArray list(List<Param> params) throws JSONException {
        JSONArray a = new JSONArray();
        for (Param p : params) a.put(p.describe());
        return a;
    }

    /**
     * The parameter values for one step
     */
    public static final class Args {
        private final Map<String, Object> values;

        private Args(Map<String, Object> values) {
            this.values = values;
        }

        public double number(String name) {
            return (Double) get(name);
        }

        public boolean bool(String name) {
            return (Boolean) get(name);
        }

        public Args preset(String name) {
            return (Args) get(name);
        }

        private Object get(String name) {
            Object v = values.get(name);
            if (v == null) throw new IllegalArgumentException("this command has no parameter called " + name);
            return v;
        }
    }
}

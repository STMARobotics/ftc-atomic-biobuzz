package org.firstinspires.ftc.teamcode.autokit;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
import com.seattlesolvers.solverslib.command.Subsystem;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.lang.reflect.Constructor;
import java.lang.reflect.Field;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import java.util.function.IntSupplier;
import java.util.function.LongSupplier;

/**
 * Finds what the robot can do without anyone registering it, so the editor can offer it:
 *
 *   "call": a method on one of the robot's subsystems, like intake.setIntaking(true). Happens at once.
 *   "run":  one of your Command classes, built with its subsystems filled in, the rest typed in the editor.
 *
 * Only what can be typed in is offered: numbers, on/off, text, and choices from an enum.
 * Subsystems are the public fields of the robot that are SolversLib Subsystems, command classes are
 * anything under the package prefix that extends Command. Parameter names aren't available on the robot's
 * Android, so the editor labels them by what they are.
 */
final class AutoReflect<R> {

    private final Class<?> rootType;
    private final Function<R, Object> rootOf;
    private final String packagePrefix;
    private List<Sub> subsystems;
    private List<Cmd> commands;

    AutoReflect(Class<?> rootType, Function<R, Object> rootOf, String packagePrefix) {
        this.rootType = rootType;
        this.rootOf = rootOf;
        this.packagePrefix = packagePrefix;
    }

    // ---- what a value looks like ----

    private static final class Arg {
        final String type; // number, bool, text or choice
        final boolean whole;
        final Class<?> java;
        final Object[] options; // enum constants
        String label = "";

        Arg(String type, boolean whole, Class<?> java, Object[] options) {
            this.type = type;
            this.whole = whole;
            this.java = java;
            this.options = options;
        }

        static Arg of(Class<?> t, boolean allowSuppliers) {
            if (t == boolean.class || t == Boolean.class || (allowSuppliers && t == BooleanSupplier.class)) {
                return new Arg("bool", false, t, null);
            }
            if (t == int.class || t == Integer.class || t == long.class || t == Long.class
                    || t == short.class || t == Short.class || t == byte.class || t == Byte.class
                    || (allowSuppliers && (t == IntSupplier.class || t == LongSupplier.class))) {
                return new Arg("number", true, t, null);
            }
            if (t == double.class || t == Double.class || t == float.class || t == Float.class
                    || (allowSuppliers && t == DoubleSupplier.class)) {
                return new Arg("number", false, t, null);
            }
            if (t == String.class) return new Arg("text", false, t, null);
            if (t.isEnum()) return new Arg("choice", false, t, t.getEnumConstants());
            return null;
        }

        Object fallback() {
            switch (type) {
                case "bool":
                    return false;
                case "text":
                    return "";
                case "choice":
                    return options.length == 0 ? "" : ((Enum<?>) options[0]).name();
                default:
                    return 0;
            }
        }

        JSONObject describe(int index) throws JSONException {
            JSONObject o = new JSONObject().put("name", String.valueOf(index)).put("label", label)
                    .put("type", type).put("default", fallback());
            if (whole) o.put("whole", true);
            if (options != null) {
                JSONArray names = new JSONArray();
                for (Object e : options) names.put(((Enum<?>) e).name());
                o.put("options", names);
            }
            return o;
        }

        /**
         * The Java value for what was typed. Throws IllegalArgumentException with what's wrong
         */
        Object make(Object typed) {
            if (typed == null || typed == JSONObject.NULL) typed = fallback();
            switch (type) {
                case "bool": {
                    if (!(typed instanceof Boolean)) throw new IllegalArgumentException("\"" + label + "\" should be on or off");
                    boolean v = (Boolean) typed;
                    if (java == BooleanSupplier.class) return (BooleanSupplier) () -> v;
                    return v;
                }
                case "text":
                    return String.valueOf(typed);
                case "choice":
                    for (Object e : options) if (((Enum<?>) e).name().equals(String.valueOf(typed))) return e;
                    throw new IllegalArgumentException("\"" + label + "\" has no choice called \"" + typed + "\"");
                default: {
                    if (!(typed instanceof Number) || Double.isNaN(((Number) typed).doubleValue())
                            || Double.isInfinite(((Number) typed).doubleValue())) {
                        throw new IllegalArgumentException("\"" + label + "\" isn't a number");
                    }
                    double d = ((Number) typed).doubleValue();
                    if (java == double.class || java == Double.class) return d;
                    if (java == float.class || java == Float.class) return (float) d;
                    if (java == DoubleSupplier.class) return (DoubleSupplier) () -> d;
                    long whole = Math.round(d);
                    if (java == long.class || java == Long.class) return whole;
                    if (java == short.class || java == Short.class) return (short) whole;
                    if (java == byte.class || java == Byte.class) return (byte) whole;
                    if (java == LongSupplier.class) return (LongSupplier) () -> whole;
                    if (java == IntSupplier.class) return (IntSupplier) () -> (int) whole;
                    return (int) whole;
                }
            }
        }
    }

    private static String typeWord(Arg a) {
        switch (a.type) {
            case "bool":
                return "On / off";
            case "text":
                return "Text";
            case "choice":
                return "Choice";
            default:
                return a.whole ? "Whole number" : "Number";
        }
    }

    /**
     * "setFeedSpeed" -> "Feed speed"
     */
    private static String words(String camel) {
        StringBuilder out = new StringBuilder();
        for (int i = 0; i < camel.length(); i++) {
            char c = camel.charAt(i);
            if (i > 0 && Character.isUpperCase(c) && !Character.isUpperCase(camel.charAt(i - 1))) out.append(' ');
            out.append(i == 0 ? Character.toUpperCase(c) : Character.toLowerCase(c));
        }
        return out.toString();
    }

    private static void label(List<Arg> args, String single) {
        for (int i = 0; i < args.size(); i++) {
            Arg a = args.get(i);
            a.label = args.size() == 1 && !single.isEmpty() ? single : typeWord(a) + (args.size() > 1 ? " " + (i + 1) : "");
        }
    }

    // ---- subsystem methods ----

    private static final class Call {
        final Method method;
        final String signature;
        final List<Arg> args;

        Call(Method method, String signature, List<Arg> args) {
            this.method = method;
            this.signature = signature;
            this.args = args;
        }
    }

    private static final class Sub {
        final String name;
        final Field field;
        final List<Call> calls = new ArrayList<>();

        Sub(String name, Field field) {
            this.name = name;
            this.field = field;
        }
    }

    private static String signature(Method m) {
        StringBuilder s = new StringBuilder(m.getName()).append('(');
        Class<?>[] types = m.getParameterTypes();
        for (int i = 0; i < types.length; i++) s.append(i == 0 ? "" : ",").append(types[i].getSimpleName());
        return s.append(')').toString();
    }

    private static boolean ours(Class<?> declaring) {
        String n = declaring.getName();
        return !(n.startsWith("java.") || n.startsWith("javax.") || n.startsWith("android.")
                || n.startsWith("kotlin.") || n.startsWith("com.seattlesolvers."));
    }

    private synchronized List<Sub> subsystems() {
        if (subsystems != null) return subsystems;
        List<Sub> found = new ArrayList<>();
        for (Field f : rootType.getFields()) {
            if (Modifier.isStatic(f.getModifiers()) || !Subsystem.class.isAssignableFrom(f.getType())) continue;
            Sub sub = new Sub(f.getName(), f);
            for (Method m : f.getType().getMethods()) {
                if (Modifier.isStatic(m.getModifiers()) || m.getReturnType() != void.class || !ours(m.getDeclaringClass())) {
                    continue;
                }
                String n = m.getName();
                if (n.equals("periodic") || n.equals("simulationPeriodic") || n.equals("telemetrize")) continue;
                List<Arg> args = new ArrayList<>();
                for (Class<?> t : m.getParameterTypes()) {
                    Arg a = Arg.of(t, false);
                    if (a == null) {
                        args = null;
                        break;
                    }
                    args.add(a);
                }
                if (args == null) continue;
                String single = n.matches("(set|enable|is|use)[A-Z].*") ? words(n.replaceFirst("^(set|enable|is|use)", "")) : "";
                label(args, single);
                sub.calls.add(new Call(m, signature(m), args));
            }
            Collections.sort(sub.calls, new Comparator<Call>() {
                @Override
                public int compare(Call a, Call b) {
                    return a.signature.compareTo(b.signature);
                }
            });
            if (!sub.calls.isEmpty()) found.add(sub);
        }
        subsystems = found;
        return found;
    }

    // ---- command classes ----

    private static final class Slot {
        final Field inject; // a subsystem to fill in, or
        final boolean robot; // the robot itself, or
        final Arg arg; // something typed in

        Slot(Field inject, boolean robot, Arg arg) {
            this.inject = inject;
            this.robot = robot;
            this.arg = arg;
        }
    }

    private static final class Cmd {
        final Class<?> type;
        final Constructor<?> constructor;
        final List<Slot> slots;
        final List<Arg> args = new ArrayList<>();

        Cmd(Class<?> type, Constructor<?> constructor, List<Slot> slots) {
            this.type = type;
            this.constructor = constructor;
            this.slots = slots;
            for (Slot s : slots) if (s.arg != null) args.add(s.arg);
        }

        String label() {
            String n = type.getSimpleName();
            return words(n.endsWith("Command") && n.length() > 7 ? n.substring(0, n.length() - 7) : n);
        }
    }

    private synchronized List<Cmd> commands() {
        if (commands != null) return commands;
        List<Cmd> found = new ArrayList<>();
        for (Class<?> c : ClassScan.find(packagePrefix)) {
            try {
                if (!Command.class.isAssignableFrom(c) || c.isInterface() || Modifier.isAbstract(c.getModifiers())
                        || !Modifier.isPublic(c.getModifiers()) || c.getName().contains(".autokit.")) {
                    continue;
                }
                Cmd best = null;
                for (Constructor<?> k : c.getConstructors()) {
                    Cmd candidate = plan(c, k);
                    if (candidate != null && (best == null || candidate.args.size() > best.args.size())) best = candidate;
                }
                if (best != null) found.add(best);
            } catch (Throwable unusable) {
                // skip it
            }
        }
        Collections.sort(found, new Comparator<Cmd>() {
            @Override
            public int compare(Cmd a, Cmd b) {
                return a.type.getSimpleName().compareTo(b.type.getSimpleName());
            }
        });
        commands = found;
        return found;
    }

    // how to build one with this constructor, null if some part of it can't be filled in or typed
    private Cmd plan(Class<?> type, Constructor<?> k) {
        List<Slot> slots = new ArrayList<>();
        List<Arg> typed = new ArrayList<>();
        for (Class<?> t : k.getParameterTypes()) {
            Arg a = Arg.of(t, true);
            if (a != null) {
                typed.add(a);
                slots.add(new Slot(null, false, a));
                continue;
            }
            if (t == rootType) {
                slots.add(new Slot(null, true, null));
                continue;
            }
            Field owner = null;
            if (!t.isInterface() && !Modifier.isAbstract(t.getModifiers())) {
                for (Sub s : subsystems()) {
                    if (t.isAssignableFrom(s.field.getType())) {
                        owner = s.field;
                        break;
                    }
                }
            }
            if (owner == null) return null;
            slots.add(new Slot(owner, false, null));
        }
        label(typed, "");
        return new Cmd(type, k, slots);
    }

    // ---- for the editor ----

    JSONObject describe() throws JSONException {
        JSONArray subs = new JSONArray();
        for (Sub s : subsystems()) {
            JSONArray calls = new JSONArray();
            for (Call c : s.calls) {
                JSONArray params = new JSONArray();
                for (int i = 0; i < c.args.size(); i++) params.put(c.args.get(i).describe(i));
                calls.put(new JSONObject().put("method", c.signature).put("name", c.method.getName()).put("params", params));
            }
            subs.put(new JSONObject().put("name", s.name).put("type", s.field.getType().getSimpleName())
                    .put("calls", calls));
        }
        JSONArray cmds = new JSONArray();
        for (Cmd c : commands()) {
            JSONArray params = new JSONArray();
            for (int i = 0; i < c.args.size(); i++) params.put(c.args.get(i).describe(i));
            cmds.put(new JSONObject().put("name", c.type.getSimpleName()).put("label", c.label()).put("params", params));
        }
        return new JSONObject().put("subsystems", subs).put("commands", cmds);
    }

    /**
     * {"type": "call", "target": "intake", "method": "setIntaking(boolean)", "args": [true]}
     *
     * @param robot null while only checking
     * @return the command to run, null if there's a problem or only checking
     */
    Command call(R robot, JSONObject step, String where, List<String> problems) {
        String target = step.optString("target");
        String method = step.optString("method");
        Call found = null;
        Sub owner = null;
        for (Sub s : subsystems()) {
            if (!s.name.equals(target)) continue;
            owner = s;
            for (Call c : s.calls) if (c.signature.equals(method)) found = c;
        }
        if (found == null) {
            problems.add(where + ": the robot code has no " + target + "." + method);
            return null;
        }
        Object[] values = values(found.args, step.optJSONArray("args"), where, problems);
        if (values == null || robot == null) return null;
        Object subsystem;
        try {
            subsystem = owner.field.get(rootOf.apply(robot));
        } catch (IllegalAccessException e) {
            problems.add(where + ": can't reach " + target);
            return null;
        }
        Method m = found.method;
        String what = target + "." + method;
        return new InstantCommand(() -> {
            try {
                m.invoke(subsystem, values);
            } catch (InvocationTargetException e) {
                System.err.println("AutoEditor: " + what + " failed: " + e.getCause());
            } catch (IllegalAccessException e) {
                System.err.println("AutoEditor: " + what + " isn't allowed: " + e);
            }
        });
    }

    /**
     * {"type": "run", "command": "WaitForHiveTipCommand", "args": [5000], "timeoutMs": 8000}
     * timeoutMs is optional: stop it after that long
     */
    Command run(R robot, JSONObject step, String where, List<String> problems) {
        String name = step.optString("command");
        Cmd found = null;
        for (Cmd c : commands()) if (c.type.getSimpleName().equals(name)) found = c;
        if (found == null) {
            problems.add(where + ": the robot code has no command class called " + name);
            return null;
        }
        Object[] typed = values(found.args, step.optJSONArray("args"), where + " (" + found.label() + ")", problems);
        double timeout = step.optDouble("timeoutMs", 0);
        if (typed == null || robot == null) return null;
        try {
            Object root = rootOf.apply(robot);
            Object[] all = new Object[found.slots.size()];
            int next = 0;
            for (int i = 0; i < all.length; i++) {
                Slot s = found.slots.get(i);
                all[i] = s.arg != null ? typed[next++] : s.robot ? root : s.inject.get(root);
            }
            Command command = (Command) found.constructor.newInstance(all);
            if (timeout > 0) return new ParallelRaceGroup(new AlwaysEnds(command), new WaitCommand((long) timeout));
            return command;
        } catch (InvocationTargetException e) {
            problems.add(where + ": " + found.label() + " couldn't be made: " + e.getCause());
        } catch (ReflectiveOperationException e) {
            problems.add(where + ": " + found.label() + " couldn't be made: " + e);
        }
        return null;
    }

    private static Object[] values(List<Arg> args, JSONArray typed, String where, List<String> problems) {
        Object[] values = new Object[args.size()];
        boolean ok = true;
        for (int i = 0; i < values.length; i++) {
            try {
                values[i] = args.get(i).make(typed == null ? null : typed.opt(i));
            } catch (IllegalArgumentException e) {
                problems.add(where + ": " + e.getMessage());
                ok = false;
            }
        }
        return ok ? values : null;
    }
}

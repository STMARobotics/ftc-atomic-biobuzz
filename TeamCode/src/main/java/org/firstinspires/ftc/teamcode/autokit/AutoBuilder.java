package org.firstinspires.ftc.teamcode.autokit;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.paths.interpolator.PiecewiseInterpolator;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.IntConsumer;

/**
 * Turns an auto file (what the web editor saves) into Pedro paths and SolversLib commands.
 *
 * The file is a visualizer.pedropathing.com project ("startPoint" and "lines") plus a "routine": the steps in
 * order. Steps:
 *   {"type": "path", "id": "toFlower"}                       drive that path
 *   {"type": "command", "name": "shoot", "args": {...}}      one of AutoCommands
 *   {"type": "call", "target": "intake", "method": "setIntaking(boolean)", "args": [true]}   a subsystem method
 *   {"type": "run", "command": "WaitForHiveTipCommand", "args": [5000], "timeoutMs": 8000}  a Command class
 *   {"type": "wait", "ms": 2000}
 *   {"type": "parallel" | "race" | "deadline", "steps": []}  at the same time (deadline: until the first is done)
 * A path can have "speed" (fraction of full) and "events": things that happen partway along it.
 *
 * Autos are drawn for one alliance. For the other one everything is flipped, how is in shared.json's "field".
 */
public final class AutoBuilder<R> {

    // a path that isn't done after (its length / this speed) + FOLLOW_SLACK_MS gives up and the auto moves on
    private static final double FOLLOW_TIMEOUT_IN_PER_SEC = 20;
    private static final long FOLLOW_SLACK_MS = 2000;

    private final AutoCommands<R> commands;
    private final JSONObject auto;
    private final JSONObject shared;
    private final boolean flipped;
    private final List<String> problems = new ArrayList<>();

    // set while building for real, null while only checking
    private R robot;
    private AutoDrive drive;
    private IntConsumer onStep;

    /**
     * @param flipped true for the alliance the auto wasn't drawn for
     */
    public AutoBuilder(AutoCommands<R> commands, JSONObject auto, JSONObject shared, boolean flipped) {
        this.commands = commands;
        this.auto = auto;
        this.shared = shared;
        this.flipped = flipped;
    }

    /**
     * Everything wrong with the auto, empty if it's good to run. Doesn't need a robot
     */
    public List<String> check() {
        problems.clear();
        robot = null;
        drive = null;
        walk();
        return new ArrayList<>(problems);
    }

    /**
     * Where the robot starts
     */
    public Pose startPose() {
        try {
            JSONObject start = auto.getJSONObject("startPoint");
            double[] p = point(start);
            return new Pose(p[0], p[1], Math.toRadians(heading(start.optDouble("headingDeg", 0))));
        } catch (JSONException e) {
            throw new IllegalArgumentException("the auto has no start point");
        }
    }

    /**
     * The whole routine as one command. Run check() first
     *
     * @param onStep told which step of the routine is starting, can be null
     */
    public Command build(R robot, AutoDrive drive, IntConsumer onStep) {
        problems.clear();
        this.robot = robot;
        this.drive = drive;
        this.onStep = onStep;
        Command command = walk();
        if (!problems.isEmpty()) throw new IllegalStateException(problems.get(0));
        return command;
    }

    private boolean building() {
        return drive != null;
    }

    private Command walk() {
        List<Command> steps = new ArrayList<>();
        try {
            startPose();
            JSONArray routine = auto.getJSONArray("routine");
            for (int i = 0; i < routine.length(); i++) {
                Command c = step(routine.getJSONObject(i), "step " + (i + 1));
                if (c == null) continue;
                if (onStep != null) {
                    int index = i;
                    steps.add(new InstantCommand(() -> onStep.accept(index)));
                }
                steps.add(c);
            }
        } catch (JSONException e) {
            problems.add("the file is missing something: " + e.getMessage());
        } catch (IllegalArgumentException | IllegalStateException e) {
            problems.add(e.getMessage());
        }
        return building() ? new SequentialCommandGroup(steps.toArray(new Command[0])) : null;
    }

    // null while only checking (or for a broken step)
    private Command step(JSONObject s, String where) throws JSONException {
        String type = s.optString("type");
        switch (type) {
            case "path":
                return pathStep(s.optString("id"), where);
            case "wait": {
                double ms = s.optDouble("ms", -1);
                if (!(ms >= 0)) problems.add(where + ": the wait needs a time");
                return building() ? new WaitCommand((long) ms) : null;
            }
            case "command": {
                String name = s.optString("name");
                AutoCommands.Definition<R> d = commands.get(name);
                if (d == null) {
                    problems.add(where + ": the robot code has no command called \"" + name + "\"");
                    return null;
                }
                AutoCommands.Args args = commands.args(d, s.optJSONObject("args"), shared,
                        where + " (" + d.label + ")", problems);
                return building() ? d.create(robot, args) : null;
            }
            case "call":
                return commands.callStep(building() ? robot : null, s, where, problems);
            case "run":
                return commands.runStep(building() ? robot : null, s, where, problems);
            case "sequence":
            case "parallel":
            case "race":
            case "deadline": {
                JSONArray inner = s.optJSONArray("steps");
                List<Command> children = new ArrayList<>();
                for (int i = 0; inner != null && i < inner.length(); i++) {
                    Command c = step(inner.getJSONObject(i), where + "." + (i + 1));
                    if (c != null) children.add(c);
                }
                if (inner == null || inner.length() == 0) problems.add(where + ": this group is empty");
                if (!building() || children.isEmpty()) return null;
                return group(type, children, where);
            }
            default:
                problems.add(where + ": don't know what a \"" + type + "\" step is");
                return null;
        }
    }

    private Command group(String type, List<Command> children, String where) {
        Command[] all = children.toArray(new Command[0]);
        try {
            if (type.equals("sequence")) return new SequentialCommandGroup(all);
            if (type.equals("parallel")) return new ParallelCommandGroup(all);
            for (int i = 0; i < all.length; i++) all[i] = new AlwaysEnds(all[i]);
            if (type.equals("race")) return new ParallelRaceGroup(all);
            Command[] rest = new Command[all.length - 1];
            System.arraycopy(all, 1, rest, 0, rest.length);
            return new ParallelDeadlineGroup(all[0], rest);
        } catch (IllegalArgumentException e) {
            // SolversLib: two things at once that both need the same part of the robot
            problems.add(where + ": two steps in this group use the same part of the robot, they can't run at once");
            return null;
        }
    }

    // ---- paths ----

    private Command pathStep(String id, String where) throws JSONException {
        JSONArray lines = auto.getJSONArray("lines");
        JSONObject start = auto.getJSONObject("startPoint");
        double[] from = point(start);
        for (int i = 0; i < lines.length(); i++) {
            JSONObject line = lines.getJSONObject(i);
            if (!line.optString("id").equals(id)) {
                from = endOf(line, from); // a path starts where the one before it ends
                continue;
            }
            String name = line.optString("name");
            if (name.isEmpty()) name = "path " + (i + 1);
            List<Segment> segments = new ArrayList<>();
            addSegments(line, from, 1.0, !hasHeading(line) || !isGroup(line), segments);
            if (segments.isEmpty()) {
                problems.add(where + ": \"" + name + "\" has nothing in it");
                return null;
            }
            Path path = assemble(line, segments);
            List<Event> events = events(line.optJSONArray("events"), where + " (" + name + ")");
            if (!building()) return null;
            Command follow = drive.follow(path, timeoutMs(segments));
            return events.isEmpty() ? follow : withEvents(follow, segments, events);
        }
        problems.add(where + ": it drives a path that doesn't exist anymore");
        return null;
    }

    private static final class Segment {
        Path path;
        double[] from, to;
        double speed;
    }

    private static boolean isGroup(JSONObject line) {
        return line.optJSONArray("segments") != null;
    }

    private static boolean hasHeading(JSONObject line) {
        return line.optJSONObject("heading") != null;
    }

    private double[] endOf(JSONObject line, double[] from) throws JSONException {
        JSONArray children = line.optJSONArray("segments");
        if (children == null) return point(line.getJSONObject("endPoint"));
        for (int i = 0; i < children.length(); i++) from = endOf(children.getJSONObject(i), from);
        return from;
    }

    // a path is one curve, or a group of them driven without stopping
    private void addSegments(JSONObject line, double[] from, double speed, boolean ownHeadings, List<Segment> out)
            throws JSONException {
        speed = line.optDouble("speed", speed);
        if (!(speed > 0 && speed <= 1)) {
            problems.add("\"" + line.optString("name") + "\": speed has to be between 0 and 100%");
            speed = 1;
        }
        JSONArray children = line.optJSONArray("segments");
        if (children != null) {
            for (int i = 0; i < children.length(); i++) {
                JSONObject child = children.getJSONObject(i);
                addSegments(child, from, speed, ownHeadings, out);
                from = endOf(child, from);
            }
            return;
        }
        Segment s = new Segment();
        s.from = from;
        s.to = point(line.getJSONObject("endPoint"));
        s.speed = speed;
        JSONArray through = line.optJSONArray("throughPoints");
        boolean useThrough = through != null && through.length() > 0;
        JSONArray inner = useThrough ? through : line.optJSONArray("controlPoints");
        List<Pose> poses = new ArrayList<>();
        poses.add(pose(s.from));
        for (int i = 0; inner != null && i < inner.length(); i++) poses.add(pose(point(inner.getJSONObject(i))));
        poses.add(pose(s.to));
        Pose[] all = poses.toArray(new Pose[0]);
        if (useThrough) s.path = Paths.through(all);
        else if (all.length == 2) s.path = Paths.line(all[0], all[1]);
        else s.path = Paths.curve(all);
        if (ownHeadings) s.path = withHeading(s.path, line.optJSONObject("heading"));
        out.add(s);
    }

    private Path assemble(JSONObject line, List<Segment> segments) throws JSONException {
        Path[] parts = new Path[segments.size()];
        for (int i = 0; i < parts.length; i++) {
            Segment s = segments.get(i);
            parts[i] = building() && s.speed < 1 ? drive.atSpeed(s.path, s.speed) : s.path;
        }
        if (!isGroup(line)) return parts[0];
        Path joined = Paths.path(parts);
        // a heading on the group runs across all of it, instead of each part's own
        return hasHeading(line) ? withHeading(joined, line.getJSONObject("heading")) : joined;
    }

    private Path withHeading(Path path, JSONObject h) throws JSONException {
        String type = h == null ? "tangential" : h.optString("type", "tangential");
        switch (type) {
            case "constant":
                return path.constant(radians(h.getDouble("degrees")));
            case "linear":
                return path.linear(radians(h.getDouble("startDeg")), radians(h.getDouble("endDeg")));
            case "tangential":
                return h != null && h.optBoolean("reverse") ? path.reverseTangent() : path.tangent();
            case "piecewise":
                return path.heading(piecewise(h.getJSONObject("piecewiseHeading").getJSONArray("segments")));
            default:
                throw new IllegalArgumentException("don't know the heading type \"" + type + "\"");
        }
    }

    private Interpolator piecewise(JSONArray pieces) throws JSONException {
        PiecewiseInterpolator result = Interpolator.piecewise();
        double done = 0;
        double previousEndDeg = Double.NaN;
        for (int i = 0; i < pieces.length(); i++) {
            JSONObject piece = pieces.getJSONObject(i);
            double until = i == pieces.length() - 1 ? 1 : Math.min(1, piece.getDouble("endProgress"));
            if (until <= done) continue;
            JSONObject p = piece.optJSONObject("parameters");
            if (p == null) p = new JSONObject();
            boolean carryOn = piece.optBoolean("continueFromPrevious") && !Double.isNaN(previousEndDeg);
            Interpolator part;
            String type = piece.optString("interpolationType");
            previousEndDeg = Double.NaN;
            switch (type) {
                case "tangential":
                    part = Interpolator.tangent;
                    break;
                case "constant": {
                    double deg = carryOn ? previousOr(pieces, i) : p.optDouble("degrees", 0);
                    part = Interpolator.constant(radians(deg));
                    previousEndDeg = deg;
                    break;
                }
                case "linear": {
                    double from = carryOn ? previousOr(pieces, i) : p.optDouble("startDeg", 0);
                    double to = p.optDouble("endDeg", 0);
                    part = Interpolator.linear(radians(from), radians(to));
                    previousEndDeg = to;
                    break;
                }
                case "facing-point":
                    part = Interpolator.facingPoint(pose(point(p.getJSONObject("point"))));
                    break;
                default:
                    throw new IllegalArgumentException("don't know the heading type \"" + type + "\"");
            }
            if (piece.optBoolean("reversed") && !type.equals("constant")) part = part.reverse();
            result.until(until, part);
            done = until;
        }
        if (done == 0) throw new IllegalArgumentException("a piecewise heading has no pieces");
        return result;
    }

    // the angle the piece before this one ended on
    private static double previousOr(JSONArray pieces, int i) throws JSONException {
        JSONObject before = pieces.getJSONObject(i - 1);
        JSONObject p = before.optJSONObject("parameters");
        if (p == null) return 0;
        if (before.optString("interpolationType").equals("linear")) return p.optDouble("endDeg", 0);
        return p.optDouble("degrees", 0);
    }

    private static long timeoutMs(List<Segment> segments) {
        double ms = 0;
        for (Segment s : segments) {
            // rough length: add up straight hops along the curve
            double length = 0;
            Pose last = s.path.get(0);
            for (int i = 1; i <= 20; i++) {
                Pose p = s.path.get(i / 20.0);
                length += Math.hypot(p.x() - last.x(), p.y() - last.y());
                last = p;
            }
            ms += length / (FOLLOW_TIMEOUT_IN_PER_SEC * s.speed) * 1000;
        }
        return (long) ms + FOLLOW_SLACK_MS;
    }

    // ---- events ----

    private static final class Event {
        String when;
        double value;
        final List<Command> actions = new ArrayList<>();
        boolean done;

        void fire() {
            if (done) return;
            done = true;
            for (Command c : actions) c.initialize(); // they're all instant
        }
    }

    private List<Event> events(JSONArray list, String where) throws JSONException {
        List<Event> events = new ArrayList<>();
        for (int i = 0; list != null && i < list.length(); i++) {
            JSONObject e = list.getJSONObject(i);
            Event event = new Event();
            event.when = e.optString("when");
            event.value = e.optDouble("value", -1);
            String label = where + " event " + (i + 1);
            if (!event.when.equals("fromStart") && !event.when.equals("fromEnd") && !event.when.equals("fraction")) {
                problems.add(label + ": don't know when it should happen");
            }
            if (!(event.value >= 0)) problems.add(label + ": needs a number");
            JSONArray steps = e.optJSONArray("steps");
            for (int j = 0; steps != null && j < steps.length(); j++) {
                JSONObject s = steps.getJSONObject(j);
                if (s.optString("type").equals("call")) {
                    Command call = commands.callStep(building() ? robot : null, s, label, problems);
                    if (call != null) event.actions.add(call);
                    continue;
                }
                AutoCommands.Definition<R> d = commands.get(s.optString("name"));
                if (d == null) {
                    problems.add(label + ": the robot code has no command called \"" + s.optString("name") + "\"");
                } else if (!d.isInstant()) {
                    problems.add(label + ": \"" + d.label + "\" takes a while, it can't happen partway along a path");
                } else {
                    AutoCommands.Args args = commands.args(d, s.optJSONObject("args"), shared, label, problems);
                    if (building()) event.actions.add(d.create(robot, args));
                }
            }
            events.add(event);
        }
        return events;
    }

    /**
     * Follows the path and does each event once: when the robot gets there, or when the path ends if it never
     * did (stuck)
     */
    private Command withEvents(Command follow, List<Segment> segments, List<Event> events) {
        double[] begin = segments.get(0).from;
        double[] end = segments.get(segments.size() - 1).to;
        double straight = Math.hypot(end[0] - begin[0], end[1] - begin[1]);
        List<Command> watchers = new ArrayList<>();
        for (Event event : events) {
            BooleanSupplier there;
            if (event.when.equals("fromStart")) {
                there = () -> distanceTo(begin) >= event.value;
            } else {
                double within = event.when.equals("fromEnd") ? event.value : (1 - event.value) * straight;
                there = () -> distanceTo(end) <= within;
            }
            watchers.add(new SequentialCommandGroup(new WaitUntilCommand(there), new InstantCommand(event::fire)));
        }
        return new SequentialCommandGroup(
                new InstantCommand(() -> {
                    for (Event event : events) event.done = false;
                }),
                new ParallelDeadlineGroup(follow, watchers.toArray(new Command[0])),
                new InstantCommand(() -> {
                    for (Event event : events) event.fire();
                }));
    }

    private double distanceTo(double[] point) {
        Pose now = drive.pose();
        return Math.hypot(point[0] - now.x(), point[1] - now.y());
    }

    // ---- points and flipping ----

    // a point's field position, from the shared point it's linked to if it has one
    private double[] point(JSONObject p) throws JSONException {
        String link = p.optString("link");
        if (!link.isEmpty()) {
            JSONObject points = shared.optJSONObject("points");
            JSONObject linked = points == null ? null : points.optJSONObject(link);
            if (linked == null) problems.add("there's no saved point called \"" + link + "\"");
            else p = linked;
        }
        return flip(p.getDouble("x"), p.getDouble("y"));
    }

    private static Pose pose(double[] p) {
        return new Pose(p[0], p[1], 0);
    }

    private String mirror() {
        JSONObject field = shared.optJSONObject("field");
        return field == null ? "rotate" : field.optString("mirror", "rotate");
    }

    private double[] flip(double x, double y) {
        if (!flipped) return new double[]{x, y};
        JSONObject field = shared.optJSONObject("field");
        double size = field == null ? 144 : field.optDouble("size", 144);
        switch (mirror()) {
            case "mirrorX":
                return new double[]{size - x, y};
            case "mirrorY":
                return new double[]{x, size - y};
            case "none":
                return new double[]{x, y};
            default: // turned half way around the middle of the field
                return new double[]{size - x, size - y};
        }
    }

    private double heading(double deg) {
        if (!flipped) return deg;
        switch (mirror()) {
            case "mirrorX":
                return 180 - deg;
            case "mirrorY":
                return -deg;
            case "none":
                return deg;
            default:
                return deg + 180;
        }
    }

    private double radians(double deg) {
        return Math.toRadians(heading(deg));
    }
}

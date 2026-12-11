"""
Turns a visualizer.pedropathing.com file (.pp.json) into autos: <Name>Auto (the routine) plus
<Name>RedAuto and <Name>BlueAuto (the OpModes you pick on the driver station). See PathAuto.

    python tools/pp_to_auto.py path/to/file.pp.json Name

Draw the paths for RED. Blue is the same auto turned around the middle of the field (PathAuto).

Robot actions come from the visualizer's named waits (wait before / wait after on a path, or a wait step).
The wait time still happens, the name picks the action:
    shoot          spin up, aim, fire everything (PathAuto.shoot())
    intake         intake on
    intake off     intake off (also "stop intake")
    anything else  just waits
"""
import json
import os
import sys

OUT_DIR = os.path.join("TeamCode", "src", "main", "java", "org", "firstinspires", "ftc", "teamcode", "OpModes", "autos")
PACKAGE = "org.firstinspires.ftc.teamcode.OpModes.autos"


def num(v):
    return ("%.3f" % v).rstrip("0").rstrip(".")


def action(name, ms, warnings):
    """Java steps for a named wait"""
    steps = []
    key = (name or "").strip().lower()
    if key == "shoot":
        steps.append("shoot()")
    elif key in ("intake", "intake on"):
        steps.append("intakeOn()")
    elif key in ("intake off", "stop intake"):
        steps.append("intakeOff()")
    elif key:
        warnings.append('wait named "%s" isn\'t an action, it just waits' % name)
    if ms and ms > 0:
        steps.append("waitMs(%d)" % ms)
    return steps


def bezier(pts, t):
    while len(pts) > 1:
        pts = [((1 - t) * a[0] + t * b[0], (1 - t) * a[1] + t * b[1]) for a, b in zip(pts, pts[1:])]
    return pts[0]


def inside(poly, x, y):
    hit = False
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            hit = not hit
    return hit


def distance_to(poly, x, y):
    if inside(poly, x, y):
        return 0.0
    best = float("inf")
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        dx, dy = x2 - x1, y2 - y1
        t = max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy or 1)))
        best = min(best, ((x - x1 - t * dx) ** 2 + (y - y1 - t * dy) ** 2) ** 0.5)
    return best


def heading_call(h, name, warnings):
    kind = h.get("type", "linear")
    if kind == "linear":
        return ".linear(heading(%s), heading(%s))" % (num(h["startDeg"]), num(h["endDeg"]))
    if kind == "constant":
        deg = h.get("degrees", h.get("startDeg", 0))
        return ".constant(heading(%s))" % num(deg)
    if kind == "tangential":
        return ".reverseTangent()" if h.get("reverse") else ".tangent()"
    if kind == "piecewise":
        segs = (h.get("piecewiseHeading") or {}).get("segments") or []
        if segs:
            a = segs[0]["parameters"]["startDeg"]
            b = segs[-1]["parameters"]["endDeg"]
        else:
            a = b = h.get("startDeg", 0)
        warnings.append('"%s": piecewise heading isn\'t supported, using linear %s -> %s deg' % (name, num(a), num(b)))
        return ".linear(heading(%s), heading(%s))" % (num(a), num(b))
    warnings.append('"%s": unknown heading type %s, holding the start heading' % (name, kind))
    return ".constant(heading(%s))" % num(h.get("startDeg", 0))


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(1)
    src, name = sys.argv[1], sys.argv[2]
    with open(src, encoding="utf-8") as f:
        data = json.load(f)

    warnings = []
    lines = {line["id"]: line for line in data["lines"]}
    start = data["startPoint"]
    sx, sy, sh = start["x"], start["y"], start.get("headingDeg", 0)

    robot = data.get("robot") or {}
    half = max(robot.get("rLength", 18), robot.get("rWidth", 18)) / 2.0

    def check_wall(x, y, label):
        gap = min(x, y, 144 - x, 144 - y)
        if gap < half - 0.5:
            warnings.append('"%s" ends at (%s, %s), only %s in from a wall: the robot is %s in from its middle '
                            "to its edge, so it can't get there and that path will time out"
                            % (label, num(x), num(y), num(gap), num(half)))

    # field elements drawn in the visualizer: warn when the robot (taken as a circle the size of its narrow side,
    # so this only catches sure hits) would run into one
    shapes = [(sh_["name"], [(v["x"], v["y"]) for v in sh_["vertices"]]) for sh_ in data.get("shapes", [])]
    clearance = min(robot.get("rLength", 18), robot.get("rWidth", 18)) / 2.0

    def check_shapes(pts, label):
        for name_, poly in shapes:
            for i in range(41):
                x, y = bezier(pts, i / 40.0)
                if distance_to(poly, x, y) < clearance:
                    warnings.append('"%s" runs into %s around (%s, %s): the robot is about %s in from its middle to '
                                    "its side. Move the path (or a control point) away" % (label, name_, num(x), num(y),
                                                                                         num(clearance)))
                    break

    steps = []
    at = (sx, sy)
    first_heading = None
    for item in data.get("sequence") or [{"kind": "path", "lineId": l["id"]} for l in data["lines"]]:
        kind = item.get("kind")
        if kind == "wait":
            steps += action(item.get("name"), item.get("durationMs", item.get("ms", 0)), warnings)
            continue
        if kind != "path":
            warnings.append("skipped a sequence step of kind %s" % kind)
            continue
        line = lines[item["lineId"]]
        label = line.get("name") or line["id"]
        if line.get("kind", "atomic") != "atomic":
            warnings.append('"%s": %s paths aren\'t supported, skipped' % (label, line.get("kind")))
            continue
        steps += action(line.get("waitBeforeName"), line.get("waitBeforeMs", 0), warnings)
        pts = ["pose(%s, %s, 0)" % (num(at[0]), num(at[1]))]
        for c in line.get("controlPoints", []):
            pts.append("pose(%s, %s, 0)" % (num(c["x"]), num(c["y"])))
        end = line["endPoint"]
        check_wall(end["x"], end["y"], label)
        check_shapes([at] + [(c["x"], c["y"]) for c in line.get("controlPoints", [])] + [(end["x"], end["y"])], label)
        pts.append("pose(%s, %s, 0)" % (num(end["x"]), num(end["y"])))
        h = line.get("heading", {})
        if first_heading is None and h.get("type") in ("linear", "constant"):
            first_heading = h.get("startDeg", h.get("degrees"))
        steps.append("// %s\n                follow(path(%s)%s)" % (label, ", ".join(pts), heading_call(h, label, warnings)))
        steps += action(line.get("waitAfterName"), line.get("waitAfterMs", 0), warnings)
        at = (end["x"], end["y"])

    if first_heading is not None and abs(((first_heading - sh) + 180) % 360 - 180) > 5:
        warnings.append("the start heading is %s deg but the first path wants %s deg: the robot will spin "
                        "on the spot at the start. Fix the start heading in the visualizer if that's not meant"
                        % (num(sh), num(first_heading)))

    os.makedirs(OUT_DIR, exist_ok=True)
    body = ",\n                ".join(steps)
    note = "".join("\n * WARNING: %s" % w for w in warnings)
    files = {
        name + "Auto": """package %(pkg)s;

import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.Command;

import org.firstinspires.ftc.teamcode.OpModes.PathAuto;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Made by tools/pp_to_auto.py from %(src)s, don't edit by hand: change the paths in the visualizer and
 * run the script again. Drawn for red, PathAuto turns it around for blue.%(note)s
 */
public abstract class %(name)sAuto extends PathAuto {

    protected %(name)sAuto(Alliance alliance) {
        super(alliance);
    }

    @Override
    protected Pose startingPose() {
        return pose(%(sx)s, %(sy)s, %(sh)s);
    }

    @Override
    protected Command routine() {
        return sequence(
                %(body)s
        );
    }
}
""" % dict(pkg=PACKAGE, src=os.path.basename(src), note=note, name=name,
           sx=num(sx), sy=num(sy), sh=num(sh), body=body),
    }
    for color in ("Red", "Blue"):
        files[name + color + "Auto"] = """package %(pkg)s;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "%(name)s %(color)s", group = "%(color)s", preselectTeleOp = "ChunkMode")
public class %(name)s%(color)sAuto extends %(name)sAuto {

    public %(name)s%(color)sAuto() {
        super(Alliance.%(upper)s);
    }
}
""" % dict(pkg=PACKAGE, name=name, color=color, upper=color.upper())

    for cls, text in files.items():
        path = os.path.join(OUT_DIR, cls + ".java")
        with open(path, "w", encoding="utf-8", newline="\n") as f:
            f.write(text)
        print("wrote", path)
    for w in warnings:
        print("WARNING:", w)


if __name__ == "__main__":
    main()

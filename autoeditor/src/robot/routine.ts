// The routine is the list of steps the robot runs. The visualizer's own
// `sequence` (what playback animates) is worked out from it, so every path
// editing tool keeps working without knowing about routines.

import type { ProjectDoc } from "../io/project";
import type { BasePoint, Path, SequenceItem } from "../types";
import { atomicSegments } from "../utils/pathTraversal";
import type { CommandDef, Shared, Step } from "./types";

let commandDefs = new Map<string, CommandDef>();

/** Told what the robot can do, for names and time estimates in playback. */
export function setCommandDefs(commands: CommandDef[]) {
  commandDefs = new Map(commands.map((c) => [c.name, c]));
}

export function isGroup(step: Step): step is Extract<Step, { steps: Step[] }> {
  return "steps" in step;
}

/** The path ids the routine drives, in order. */
export function drivenPaths(routine: Step[]): string[] {
  return routine.flatMap((step) => {
    if (step.type === "path") return [step.id];
    return isGroup(step) ? drivenPaths(step.steps) : [];
  });
}

function mapSteps(steps: Step[], map: (step: Step) => Step[]): Step[] {
  return steps.flatMap((step) =>
    map(isGroup(step) ? { ...step, steps: mapSteps(step.steps, map) } : step),
  );
}

/**
 * Keep the routine matching the paths: new paths get a step next to their
 * neighbour, deleted ones lose theirs, and paths are driven in list order
 * (each one starts where the one before it ends).
 */
export function syncRoutine(routine: Step[], lines: Path[]): Step[] {
  const ids = lines.map((line) => line.id);
  const driven = drivenPaths(routine);
  if (ids.length === driven.length && ids.every((id, i) => driven[i] === id)) {
    return routine;
  }

  const result = [...routine];
  const topIndexOf = (id: string) =>
    result.findIndex((step) => drivenPaths([step]).includes(id));
  const exists = new Set(ids);

  ids.forEach((id, i) => {
    if (topIndexOf(id) >= 0) return;
    const step: Step = { type: "path", id };
    const before = ids
      .slice(0, i)
      .reverse()
      .find((other) => topIndexOf(other) >= 0);
    if (before) {
      result.splice(topIndexOf(before) + 1, 0, step);
      return;
    }
    // Replacing paths (grouping them, say): take the old one's place.
    const stale = result.findIndex(
      (s) => s.type === "path" && !exists.has(s.id),
    );
    const after = ids.slice(i + 1).find((other) => topIndexOf(other) >= 0);
    const at = stale >= 0 ? stale : after ? topIndexOf(after) : result.length;
    result.splice(at, 0, step);
  });

  const seen = new Set<string>();
  const kept = mapSteps(result, (step) => {
    if (step.type !== "path") return [step];
    if (!exists.has(step.id) || seen.has(step.id)) return [];
    seen.add(step.id);
    return [step];
  });
  let next = 0;
  return mapSteps(kept, (step) =>
    step.type === "path" ? [{ type: "path", id: ids[next++] }] : [step],
  );
}

export function sequenceFromRoutine(
  routine: Step[],
  lines: Path[],
): SequenceItem[] {
  const byId = new Map(lines.map((line) => [line.id, line]));
  const result: SequenceItem[] = [];
  const pause = (name: string, durationMs: number) => {
    if (durationMs > 0) {
      result.push({
        kind: "wait",
        id: `step-${result.length}`,
        name,
        durationMs,
      });
    }
  };
  const walk = (steps: Step[]) => {
    for (const step of steps) {
      if (step.type === "path") {
        const line = byId.get(step.id);
        if (!line) continue;
        for (const segment of atomicSegments([line])) {
          result.push({ kind: "path", lineId: segment.id });
        }
      } else if (step.type === "wait") {
        pause("Wait", step.ms);
      } else if (step.type === "command") {
        const def = commandDefs.get(step.name);
        pause(def?.label ?? step.name, def?.estimateMs ?? 0);
      } else if (isGroup(step)) {
        walk(step.steps);
      }
    }
  };
  walk(routine);
  return result;
}

export function deriveDoc(doc: ProjectDoc): ProjectDoc {
  const routine = syncRoutine(doc.routine, doc.lines);
  return { ...doc, routine, sequence: sequenceFromRoutine(routine, doc.lines) };
}

/** A routine for a plain visualizer file: its paths, with its waits between. */
export function routineFromSequence(
  sequence: SequenceItem[],
  lines: Path[],
): Step[] {
  const routine: Step[] = [];
  const done = new Set<string>();
  for (const item of sequence) {
    if (item.kind === "wait") {
      routine.push({ type: "wait", ms: item.durationMs });
      continue;
    }
    const top = lines.find((line) =>
      line.kind === "compound"
        ? atomicSegments([line]).some((s) => s.id === item.lineId)
        : line.id === item.lineId,
    );
    if (top && !done.has(top.id)) {
      done.add(top.id);
      routine.push({ type: "path", id: top.id });
    }
  }
  return syncRoutine(routine, lines);
}

/** Move every linked point to where its shared point is. Same doc if none moved. */
export function applyLinks(
  doc: ProjectDoc,
  points: Shared["points"],
): ProjectDoc {
  let moved = false;
  const place = <T extends BasePoint>(point: T): T => {
    const target = point.link ? points[point.link] : undefined;
    if (!target || (target.x === point.x && target.y === point.y)) return point;
    moved = true;
    return { ...point, x: target.x, y: target.y };
  };
  const walk = (lines: Path[]): Path[] =>
    lines.map((line) =>
      line.kind === "compound"
        ? { ...line, segments: walk(line.segments) }
        : { ...line, endPoint: place(line.endPoint) },
    );
  const next = {
    ...doc,
    startPoint: place(doc.startPoint),
    lines: walk(doc.lines),
  };
  return moved ? next : doc;
}

export function linkedPoints(doc: ProjectDoc): BasePoint[] {
  return [
    doc.startPoint,
    ...atomicSegments(doc.lines).map((s) => s.endPoint),
  ].filter((point) => point.link);
}

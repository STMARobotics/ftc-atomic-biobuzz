// Where on the field each step of the routine happens, for the markers drawn
// over the field. Driving paths are what move the robot, everything else
// happens wherever the robot is when its turn comes.

import type { ProjectDoc } from "../io/project";
import type { BasePoint } from "../types";
import {
  atomicSegments,
  flattenToAtomicSegments,
  type FlatSegment,
} from "../utils/pathTraversal";
import { isGroup } from "./routine";
import type { ActionStep, Step } from "./types";

export interface Mark {
  /** What the routine list calls the step this belongs to ("2", "3.1"). */
  focusKey: string;
  /** 1, 2, 3... in the order things happen. */
  order: number;
  x: number;
  y: number;
  kind: "action" | "wait" | "event";
  label: string;
  /** Longer text for the tooltip. */
  detail: string;
}

/** Name and values of an action, from the robot's descriptions. */
export type Describe = (step: ActionStep) => { label: string; values: string };

export function stepMarks(
  doc: Pick<ProjectDoc, "startPoint" | "lines" | "routine">,
  describe: Describe,
): Mark[] {
  const marks: Mark[] = [];
  const flat = flattenToAtomicSegments(doc.startPoint, doc.lines);
  let at: BasePoint = doc.startPoint;

  const add = (
    focusKey: string,
    where: BasePoint,
    kind: Mark["kind"],
    label: string,
    detail: string,
  ) =>
    marks.push({
      focusKey,
      order: marks.length + 1,
      x: where.x,
      y: where.y,
      kind,
      label,
      detail,
    });

  const drive = (id: string, key: string) => {
    const line = doc.lines.find((l) => l.id === id);
    if (!line) return;
    const ids = new Set(atomicSegments([line]).map((s) => s.id));
    const segments = flat.filter((s) => ids.has(s.line.id));
    if (segments.length === 0) return;
    const total = segments.reduce((sum, s) => sum + s.curve.length, 0);
    for (const event of line.events ?? []) {
      const distance =
        event.when === "fromStart"
          ? event.value
          : event.when === "fromEnd"
            ? total - event.value
            : event.value * total;
      const labels = event.steps.map((s) => describe(s));
      add(
        key,
        along(segments, total, distance),
        "event",
        labels.map((l) => l.label).join(" + "),
        labels.map((l) => `${l.label} ${l.values}`.trim()).join(", ") +
          (event.when === "fraction"
            ? ` at ${Math.round(event.value * 100)}% of the path`
            : event.when === "fromStart"
              ? ` ${event.value} in after the start`
              : ` ${event.value} in before the end`),
      );
    }
    at = segments[segments.length - 1].line.endPoint;
  };

  const walk = (steps: Step[], prefix: string) => {
    steps.forEach((step, i) => {
      const key = prefix + i;
      if (step.type === "path") {
        drive(step.id, key);
      } else if (step.type === "wait") {
        add(key, at, "wait", `Wait ${step.ms / 1000}s`, `Wait ${step.ms} ms`);
      } else if (isGroup(step)) {
        walk(step.steps, key + ".");
      } else {
        const what = describe(step);
        add(key, at, "action", what.label, `${what.label} ${what.values}`.trim());
      }
    });
  };
  walk(doc.routine, "");
  return marks;
}

/** The point `distance` inches along these segments, kept on the path. */
function along(
  segments: FlatSegment[],
  total: number,
  distance: number,
): BasePoint {
  let left = Math.min(Math.max(distance, 0), total);
  for (const segment of segments) {
    const length = segment.curve.length;
    if (left <= length || segment === segments[segments.length - 1]) {
      return segment.curve.pointAt(length > 0 ? Math.min(left / length, 1) : 1);
    }
    left -= length;
  }
  return segments[0].start;
}

// Every kind of "do something" step looks the same to the editor: a label and
// some parameters with values. This is where the three kinds (registered
// commands, subsystem calls, command classes) are turned into that.

import type {
  ActionStep,
  Args,
  CallStep,
  CommandStep,
  ParamDef,
  RobotState,
  RunStep,
  Step,
} from "./types";

export interface ActionInfo {
  label: string;
  /** What the robot code can't find, if anything. */
  missing: boolean;
  params: ParamDef[];
  /** The value of each parameter by its name. */
  values: Args;
}

export function isAction(step: Step): step is ActionStep {
  return step.type === "command" || step.type === "call" || step.type === "run";
}

/** "setFeedSpeed" -> "Set feed speed", "WaitForHiveTipCommand" -> "Wait for hive tip" */
export function words(name: string): string {
  const spaced = name
    .replace(/Command$/, "")
    .replace(/([a-z0-9])([A-Z])/g, "$1 $2")
    .toLowerCase();
  return spaced.charAt(0).toUpperCase() + spaced.slice(1);
}

export function callLabel(target: string, name: string): string {
  return `${words(target)}: ${words(name).toLowerCase()}`;
}

function byIndex(params: ParamDef[], args: unknown[]): Args {
  const values: Args = {};
  params.forEach((param, i) => {
    const v = args[i];
    values[param.name] = (v ?? param.default) as number | boolean | string;
  });
  return values;
}

export function actionInfo(
  step: ActionStep,
  info: RobotState | null,
): ActionInfo {
  if (step.type === "command") {
    const def = info?.commands.find((c) => c.name === step.name);
    return {
      label: def?.label ?? `${step.name} (unknown)`,
      missing: !def,
      params: def?.params ?? [],
      values: { ...(step.args ?? {}) },
    };
  }
  if (step.type === "call") {
    const call = info?.discovered?.subsystems
      .find((s) => s.name === step.target)
      ?.calls.find((c) => c.method === step.method);
    return {
      label: callLabel(step.target, step.method.replace(/\(.*$/, "")),
      missing: !call,
      params: call?.params ?? [],
      values: byIndex(call?.params ?? [], step.args),
    };
  }
  const cmd = info?.discovered?.commands.find((c) => c.name === step.command);
  return {
    label: cmd?.label ?? `${step.command} (unknown)`,
    missing: !cmd,
    params: cmd?.params ?? [],
    values: byIndex(cmd?.params ?? [], step.args),
  };
}

const GENERIC = /^(whole )?number \d+$/i;

/** A short line of the values, for under a step's name. */
export function summarize(
  info: ActionInfo,
  presets?: Record<string, unknown>,
): string {
  return info.params
    .map((param) => {
      const value = info.values[param.name] ?? param.default;
      if (param.type === "bool") {
        // A single on/off reads best as the word itself.
        return info.params.length === 1
          ? value
            ? "on"
            : "off"
          : `${param.label.toLowerCase()} ${value ? "on" : "off"}`;
      }
      if (param.type === "number") {
        // "Number 1" says nothing, just show the values.
        return info.params.length === 1 || GENERIC.test(param.label)
          ? String(value)
          : `${param.label.toLowerCase()} ${value}`;
      }
      return String(value);
    })
    .filter((part) => part !== "")
    .join(", ");
}

/** The same step with one parameter changed. */
export function withArg(
  step: ActionStep,
  info: ActionInfo,
  name: string,
  value: number | boolean | string,
): ActionStep {
  if (step.type === "command") {
    return { ...step, args: { ...step.args, [name]: value } };
  }
  const index = info.params.findIndex((p) => p.name === name);
  const args = info.params.map((p, i) =>
    i === index ? value : (info.values[p.name] ?? p.default),
  );
  return { ...step, args } as CallStep | RunStep;
}

export function newCommand(
  def: RobotState["commands"][number],
  presets: Record<string, Record<string, unknown>>,
): CommandStep {
  const args: Args = {};
  for (const param of def.params) {
    if (param.type !== "preset") continue;
    const first = Object.keys(presets[param.presetType ?? ""] ?? {})[0];
    args[param.name] = String(param.default || first || "");
  }
  return { type: "command", name: def.name, args };
}

export function newCall(
  target: string,
  call: { method: string; params: ParamDef[] },
): CallStep {
  return {
    type: "call",
    target,
    method: call.method,
    args: call.params.map((p) => p.default),
  };
}

export function newRun(cmd: {
  name: string;
  params: ParamDef[];
}): RunStep {
  return {
    type: "run",
    command: cmd.name,
    args: cmd.params.map((p) => p.default),
  };
}

/** Where it happens on the robot, for the field markers and tooltips. */
export function stepKind(step: ActionStep): string {
  return step.type === "call"
    ? "Subsystem call"
    : step.type === "run"
      ? "Command"
      : "Action";
}

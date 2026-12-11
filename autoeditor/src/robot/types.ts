// What the robot's server sends, and what goes into auto files on top of the
// visualizer's own format. The Java side is TeamCode/.../autokit.

export interface ParamDef {
  name: string;
  label: string;
  type: "number" | "bool" | "preset" | "text" | "choice";
  default: number | boolean | string;
  presetType?: string;
  /** For a choice: what can be picked. */
  options?: string[];
  /** A number that has to be whole. */
  whole?: boolean;
}

/** A method of one of the robot's subsystems, found by the robot code itself. */
export interface DiscoveredCall {
  /** With the parameter types, to tell overloads apart: "setIntaking(boolean)". */
  method: string;
  name: string;
  params: ParamDef[];
}

export interface DiscoveredSubsystem {
  name: string;
  type: string;
  calls: DiscoveredCall[];
}

/** A Command class of the robot code, with its subsystems filled in. */
export interface DiscoveredCommand {
  name: string;
  label: string;
  params: ParamDef[];
}

export interface Discovered {
  subsystems: DiscoveredSubsystem[];
  commands: DiscoveredCommand[];
}

export interface CommandDef {
  name: string;
  label: string;
  /** Happens at once, so it can go on a path event. */
  instant: boolean;
  /** Only for the playback estimate. */
  estimateMs: number;
  params: ParamDef[];
}

export interface PresetTypeDef {
  name: string;
  label: string;
  fields: ParamDef[];
}

export type Args = Record<string, number | boolean | string>;

export interface CommandStep {
  type: "command";
  name: string;
  args?: Args;
}

/** One subsystem method, happens at once. Values are in the order of the method's parameters. */
export interface CallStep {
  type: "call";
  target: string;
  method: string;
  args: (number | boolean | string)[];
}

/** One Command class of the robot code. timeoutMs: stop it after that long. */
export interface RunStep {
  type: "run";
  command: string;
  args: (number | boolean | string)[];
  timeoutMs?: number;
}

export type ActionStep = CommandStep | CallStep | RunStep;

export type GroupType = "parallel" | "deadline" | "race" | "sequence";

export type Step =
  | { type: "path"; id: string }
  | CommandStep
  | CallStep
  | RunStep
  | { type: "wait"; ms: number }
  | { type: GroupType; steps: Step[] };

export interface PathEvent {
  when: "fromStart" | "fromEnd" | "fraction";
  value: number;
  steps: (CommandStep | CallStep)[];
}

export interface Shared {
  field: { size: number; mirror: "rotate" | "mirrorX" | "mirrorY" | "none" };
  points: Record<string, { x: number; y: number }>;
  presets: Record<string, Record<string, Record<string, number>>>;
  settings: Record<string, number>;
}

export interface AutoInfo {
  name: string;
  inCode: boolean;
  edited: boolean;
  codeChanged: boolean;
  problems: string[];
}

export interface RobotState {
  commands: CommandDef[];
  presetTypes: PresetTypeDef[];
  settings: ParamDef[];
  /** Missing when the robot code doesn't allow it. */
  discovered?: Discovered;
  autos: AutoInfo[];
  sharedEdited: boolean;
  sharedCodeChanged: boolean;
}

export interface Live {
  running: boolean;
  opMode?: string;
  auto?: string;
  flipped?: boolean;
  step?: number;
  x?: number;
  y?: number;
  headingDeg?: number;
}

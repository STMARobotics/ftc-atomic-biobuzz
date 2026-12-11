import { getContext, setContext, untrack } from "svelte";
import { createDefaultProject, parseProject, type ProjectDoc } from "../io";
import { PROJECT_VERSION } from "../io/project";
import { confirmDialog, promptDialog } from "../lib/dialog";
import { showToast } from "../lib/toast";
import type { Prefs } from "../state/prefs.svelte";
import type { ProjectStore } from "../state/project.svelte";
import { currentFilePath } from "../stores";
import type { BasePoint } from "../types";
import { api } from "./api";
import { applyLinks, linkedPoints, setCommandDefs } from "./routine";
import type { Live, RobotState, Shared } from "./types";

const NAME_PATTERN = /^[A-Za-z0-9][A-Za-z0-9 _()'+-]{0,59}$/;
const SAVE_DELAY_MS = 600;
const LAST_AUTO_KEY = "autoeditor.lastAuto";
const LIVE_SAVE_KEY = "autoeditor.liveSave";

const EMPTY_SHARED: Shared = {
  field: { size: 144, mirror: "rotate" },
  points: {},
  presets: {},
  settings: {},
};

function remembered(key: string): string | null {
  try {
    return localStorage.getItem(key);
  } catch {
    return null;
  }
}

function remember(key: string, value: string) {
  try {
    localStorage.setItem(key, value);
  } catch {
    // private browsing: it just won't be remembered
  }
}

// Empty values the visualizer fills in. Leaving them out keeps git diffs short.
const trim = (key: string, value: unknown) =>
  (/^wait(Before|After)Ms$/.test(key) && value === 0) ||
  (/^wait(Before|After)Name$/.test(key) && value === "") ||
  (key === "fieldPoints" && Array.isArray(value) && value.length === 0)
    ? undefined
    : value;

const asFile = (value: unknown) => JSON.stringify(value, trim, 2) + "\n";

export function serializeAuto(doc: ProjectDoc): string {
  const { startPoint, lines, routine, shapes, fieldPoints, robot } = doc;
  // `sequence` isn't saved: it's worked out from the routine.
  return asFile({
    version: PROJECT_VERSION,
    startPoint,
    lines,
    routine,
    shapes,
    fieldPoints,
    robot,
  });
}

/** The connection to the robot: which auto is open, saving, and where the robot is. */
export class RobotSession {
  /** What the robot can do and which autos it has. Null until first connected. */
  info = $state.raw<RobotState | null>(null);
  shared = $state.raw<Shared>(EMPTY_SHARED);
  #savedShared = $state.raw<Shared>(EMPTY_SHARED);
  /** The open auto's name, "" before one is open. */
  name = $state("");
  online = $state(false);
  saving = $state(false);
  saveError = $state("");
  liveSave = $state(remembered(LIVE_SAVE_KEY) !== "off");
  live = $state.raw<Live>({ running: false });
  /** The routine step being looked at ("2", or "3.1" inside a group), shared by the list and the field. */
  focus = $state<string | null>(null);

  #project: ProjectStore;
  #prefs: Prefs;

  constructor(project: ProjectStore, prefs: Prefs) {
    this.#project = project;
    this.#prefs = prefs;

    // Dragging a linked point moves the shared point, and with it the others.
    $effect(() => {
      const doc = project.doc;
      untrack(() => this.#followLinks(doc));
    });

    $effect(() => {
      void project.doc;
      void this.shared;
      if (!this.liveSave || !this.dirty || !this.name) return;
      const timer = setTimeout(() => void this.save(), SAVE_DELAY_MS);
      return () => clearTimeout(timer);
    });

    $effect(() => remember(LIVE_SAVE_KEY, this.liveSave ? "on" : "off"));

    $effect(() => {
      let busy = false;
      const timer = setInterval(async () => {
        if (busy) return;
        busy = true;
        try {
          const live = await api.live();
          const wasOffline = !this.online;
          this.online = true;
          this.live = live;
          if (wasOffline) await this.#reconnected();
        } catch {
          this.online = false;
          this.live = { running: false };
        } finally {
          busy = false;
        }
      }, 300);
      return () => clearInterval(timer);
    });
  }

  get dirty(): boolean {
    return this.#project.dirty || this.shared !== this.#savedShared;
  }

  /** What's wrong with the open auto, as of the last save. */
  get problems(): string[] {
    return this.info?.autos.find((a) => a.name === this.name)?.problems ?? [];
  }

  get current() {
    return this.info?.autos.find((a) => a.name === this.name);
  }

  async #reconnected() {
    if (this.dirty && this.name) {
      await this.save();
      return;
    }
    // The robot may have restarted with new code.
    await this.#loadInfo();
    const names = this.info?.autos.map((a) => a.name) ?? [];
    const wanted = this.name || remembered(LAST_AUTO_KEY) || "";
    const next = names.includes(wanted) ? wanted : names[0];
    if (next) await this.#load(next);
  }

  async #loadInfo() {
    const [info, file] = await Promise.all([api.state(), api.readShared()]);
    setCommandDefs(info.commands);
    this.info = info;
    if (this.shared === this.#savedShared) {
      const shared = { ...EMPTY_SHARED, ...file };
      this.shared = shared;
      this.#savedShared = shared;
    }
  }

  async #load(name: string) {
    const parsed = parseProject(
      await api.readAuto(name),
      this.#prefs.fallbackRobot,
    );
    if (!parsed.ok) {
      showToast(`${name}: ${parsed.error}`, "error");
      return;
    }
    this.name = name;
    this.saveError = "";
    this.#project.load(applyLinks(parsed.doc, this.shared.points));
    currentFilePath.set(name);
    remember(LAST_AUTO_KEY, name);
  }

  /** Switch autos, saving the open one first. */
  async open(name: string) {
    if (name === this.name) return;
    if (this.dirty) {
      if (this.liveSave) {
        if (!(await this.save())) return;
      } else if (
        await confirmDialog({
          title: `Save changes to ${this.name}?`,
          confirmLabel: "Save",
        })
      ) {
        if (!(await this.save())) return;
      } else {
        this.shared = this.#savedShared;
      }
    }
    try {
      await this.#load(name);
    } catch (error) {
      showToast(`Couldn't open ${name}: ${message(error)}`, "error");
    }
  }

  #saveInFlight: Promise<boolean> | null = null;

  save(): Promise<boolean> {
    if (this.#saveInFlight) {
      return this.#saveInFlight.then(() => this.save());
    }
    if (!this.name || !this.dirty) return Promise.resolve(true);
    this.#saveInFlight = this.#save().finally(
      () => (this.#saveInFlight = null),
    );
    return this.#saveInFlight;
  }

  async #save(): Promise<boolean> {
    this.saving = true;
    try {
      const shared = this.shared;
      if (shared !== this.#savedShared) {
        await api.saveShared(asFile(shared));
        this.#savedShared = shared;
      }
      const doc = this.#project.doc;
      if (this.#project.dirty) {
        await api.saveAuto(this.name, serializeAuto(doc));
        this.#project.markSaved(doc);
      }
      await this.#loadInfo();
      this.saveError = "";
      return true;
    } catch (error) {
      this.saveError = message(error);
      return false;
    } finally {
      this.saving = false;
    }
  }

  async #askName(title: string, value: string): Promise<string | null> {
    const taken = new Set(this.info?.autos.map((a) => a.name.toLowerCase()));
    return promptDialog({
      title,
      value,
      placeholder: "My Auto",
      hint: "It shows up on the Driver Station after Restart Robot.",
      confirmLabel: "Create",
      validate: (input) => {
        const name = input.trim();
        if (!NAME_PATTERN.test(name)) {
          return "Use letters, numbers, spaces and _ - ( ) ' +";
        }
        return taken.has(name.toLowerCase())
          ? "There's already an auto with that name."
          : null;
      },
    });
  }

  async #create(name: string, doc: ProjectDoc) {
    try {
      await api.saveAuto(name, serializeAuto(doc));
      await this.#loadInfo();
      await this.#load(name);
      showToast(
        `Created ${name}. Restart Robot to see it on the Driver Station.`,
        "success",
      );
    } catch (error) {
      showToast(`Couldn't create it: ${message(error)}`, "error");
    }
  }

  async newAuto() {
    if (!(await this.save())) return;
    const name = await this.#askName("New auto", "");
    if (!name) return;
    const blank = createDefaultProject(
      this.#project.doc.robot,
      this.#prefs.settings.fieldMap,
    );
    await this.#create(name.trim(), { ...blank, shapes: [] });
  }

  async duplicate() {
    if (!(await this.save())) return;
    const name = await this.#askName("Duplicate auto", `${this.name} 2`);
    if (name) await this.#create(name.trim(), this.#project.doc);
  }

  /** Delete an auto made here, or throw away edits to one that's in the code. */
  async deleteOrReset() {
    const auto = this.current;
    if (!auto) return;
    const reset = auto.inCode;
    const confirmed = await confirmDialog({
      title: reset ? `Reset ${auto.name}?` : `Delete ${auto.name}?`,
      message: reset
        ? "Your changes to this auto are thrown away and it goes back to the version in the code. Shared points and shots stay as they are."
        : "This can't be undone.",
      confirmLabel: reset ? "Reset" : "Delete",
      danger: true,
    });
    if (!confirmed) return;
    try {
      await api.deleteAuto(auto.name);
      await this.#loadInfo();
      const names = this.info?.autos.map((a) => a.name) ?? [];
      const next = names.includes(auto.name) ? auto.name : names[0];
      if (next) await this.#load(next);
    } catch (error) {
      showToast(message(error), "error");
    }
  }

  async resetShared() {
    const confirmed = await confirmDialog({
      title: "Reset shared values?",
      message:
        "Shared points, shots and settings go back to the versions in the code, for every auto.",
      confirmLabel: "Reset",
      danger: true,
    });
    if (!confirmed) return;
    try {
      await api.revertShared();
      this.shared = this.#savedShared;
      await this.#loadInfo();
      this.#project.rewrite((doc) => applyLinks(doc, this.shared.points));
    } catch (error) {
      showToast(message(error), "error");
    }
  }

  /** Replace the open auto's contents with a file from the public visualizer. */
  importFile() {
    const input = document.createElement("input");
    input.type = "file";
    input.accept = ".pp,.json";
    input.onchange = async () => {
      const file = input.files?.[0];
      if (!file || !this.name) return;
      const parsed = parseProject(await file.text(), this.#prefs.fallbackRobot);
      if (!parsed.ok) {
        showToast(parsed.error, "error");
        return;
      }
      this.#project.apply(() => parsed.doc);
      showToast(`Imported into ${this.name}. Undo brings it back.`, "success");
    };
    input.click();
  }

  /** Change shared points, shots or settings. */
  editShared(change: (draft: Shared) => void) {
    const draft = structuredClone(this.shared);
    change(draft);
    this.shared = draft;
    // Linked points move too, in the undo history as well, or undo would
    // drag the shared point back.
    this.#project.rewrite((doc) => applyLinks(doc, draft.points));
  }

  #followLinks(doc: ProjectDoc) {
    const moved: Shared["points"] = {};
    for (const point of linkedPoints(doc)) {
      const shared = this.shared.points[point.link!];
      if (shared && (shared.x !== point.x || shared.y !== point.y)) {
        moved[point.link!] = { x: point.x, y: point.y };
      }
    }
    if (Object.keys(moved).length === 0) return;
    this.shared = {
      ...this.shared,
      points: { ...this.shared.points, ...moved },
    };
    this.#project.amend(applyLinks(doc, this.shared.points));
  }

  /** Where the robot is, as drawn (a blue robot is flipped back to red). */
  get robotPose(): (BasePoint & { headingDeg: number }) | null {
    const { running, flipped, x, y, headingDeg } = this.live;
    if (!running || x === undefined || y === undefined) return null;
    let pose = { x, y, headingDeg: headingDeg ?? 0 };
    if (flipped) {
      const { size, mirror } = this.shared.field;
      if (mirror === "rotate") {
        pose = {
          x: size - x,
          y: size - y,
          headingDeg: pose.headingDeg - 180,
        };
      } else if (mirror === "mirrorX") {
        pose = { x: size - x, y, headingDeg: 180 - pose.headingDeg };
      } else if (mirror === "mirrorY") {
        pose = { x, y: size - y, headingDeg: -pose.headingDeg };
      }
    }
    const round = (v: number) => Math.round(v * 100) / 100;
    return {
      x: round(pose.x),
      y: round(pose.y),
      headingDeg: round(((((pose.headingDeg + 180) % 360) + 360) % 360) - 180),
    };
  }
}

function message(error: unknown) {
  return error instanceof Error ? error.message : String(error);
}

const CONTEXT_KEY = Symbol("robot");

export function provideRobot(session: RobotSession) {
  setContext(CONTEXT_KEY, session);
}

export function useRobot(): RobotSession {
  return getContext<RobotSession>(CONTEXT_KEY);
}

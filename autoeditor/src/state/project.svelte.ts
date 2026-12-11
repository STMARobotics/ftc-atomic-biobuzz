import { getContext, setContext } from "svelte";
import type { ProjectDoc } from "../io";
import type { Command } from "../model/commands";
import { deriveDoc } from "../robot/routine";

const HISTORY_LIMIT = 200;
/** Edits sharing a coalesce key this close together form one undo step. */
const COALESCE_MS = 1000;

/**
 * The open project. The document is never mutated: every edit replaces it,
 * so undo history is a list of earlier documents and "unsaved" is a
 * reference comparison against the last saved one.
 */
export class ProjectStore {
  doc = $state.raw<ProjectDoc>()!;
  #undo = $state.raw<ProjectDoc[]>([]);
  #redo = $state.raw<ProjectDoc[]>([]);
  #saved = $state.raw<ProjectDoc>()!;
  #transactionBase: ProjectDoc | null = null;
  #lastCoalesced: { key: string; at: number } | null = null;

  canUndo = $derived(this.#undo.length > 0);
  canRedo = $derived(this.#redo.length > 0);
  dirty = $derived(this.doc !== this.#saved);

  constructor(doc: ProjectDoc) {
    this.doc = deriveDoc(doc);
    this.#saved = this.doc;
  }

  /**
   * Apply an edit as one undo step. Edits passing the same `coalesce` key in
   * quick succession merge, so typing a value is a single step.
   */
  apply(command: Command, options: { coalesce?: string } = {}) {
    if (this.#transactionBase) {
      this.preview(command);
      return;
    }
    const edited = command(this.doc);
    if (edited === this.doc) return;
    const next = deriveDoc(edited);

    const now = Date.now();
    const merges =
      options.coalesce !== undefined &&
      this.#lastCoalesced?.key === options.coalesce &&
      now - this.#lastCoalesced.at < COALESCE_MS;
    if (!merges) this.#record(this.doc);
    this.#lastCoalesced =
      options.coalesce === undefined
        ? null
        : { key: options.coalesce, at: now };
    this.doc = next;
  }

  /** Show an edit without recording it; `commit` records everything since as one step. */
  preview(command: Command) {
    this.#transactionBase ??= this.doc;
    const edited = command(this.doc);
    if (edited !== this.doc) this.doc = deriveDoc(edited);
  }

  commit() {
    const base = this.#transactionBase;
    this.#transactionBase = null;
    this.#lastCoalesced = null;
    if (base && base !== this.doc) this.#record(base);
  }

  cancel() {
    if (this.#transactionBase) this.doc = this.#transactionBase;
    this.#transactionBase = null;
  }

  undo() {
    this.commit();
    const previous = this.#undo.at(-1);
    if (!previous) return;
    this.#undo = this.#undo.slice(0, -1);
    this.#redo = [...this.#redo, this.doc];
    this.doc = previous;
  }

  redo() {
    this.commit();
    const next = this.#redo.at(-1);
    if (!next) return;
    this.#redo = this.#redo.slice(0, -1);
    this.#undo = [...this.#undo, this.doc];
    this.doc = next;
  }

  /** Open a different document. History starts over. */
  load(loaded: ProjectDoc, options: { saved?: boolean } = {}) {
    const doc = deriveDoc(loaded);
    this.#transactionBase = null;
    this.#lastCoalesced = null;
    this.#undo = [];
    this.#redo = [];
    this.doc = doc;
    if (options.saved ?? true) this.#saved = doc;
  }

  /** `doc` is what was written, if the open one may have moved on since. */
  markSaved(doc: ProjectDoc = this.doc) {
    this.#saved = doc;
  }

  /** Replace the document as part of the edit already under way. */
  amend(doc: ProjectDoc) {
    if (doc !== this.doc) this.doc = deriveDoc(doc);
  }

  /**
   * Apply a change from outside the project, to the history too, so undo
   * doesn't bring back what it replaced. Doesn't count as an unsaved edit.
   */
  rewrite(change: Command) {
    const map = (doc: ProjectDoc) => {
      const next = change(doc);
      return next === doc ? doc : deriveDoc(next);
    };
    const clean = this.doc === this.#saved;
    this.#undo = this.#undo.map(map);
    this.#redo = this.#redo.map(map);
    if (this.#transactionBase) {
      this.#transactionBase = map(this.#transactionBase);
    }
    const next = map(this.doc);
    this.#saved = clean ? next : map(this.#saved);
    this.doc = next;
  }

  #record(doc: ProjectDoc) {
    this.#undo = [...this.#undo, doc].slice(-HISTORY_LIMIT);
    this.#redo = [];
  }
}

const CONTEXT_KEY = Symbol("project");

export function provideProject(project: ProjectStore) {
  setContext(CONTEXT_KEY, project);
}

export function useProject(): ProjectStore {
  return getContext<ProjectStore>(CONTEXT_KEY);
}

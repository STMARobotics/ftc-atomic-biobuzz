<script lang="ts">
  import {
    ChevronDown,
    ChevronUp,
    Ellipsis,
    Layers,
    Plus,
    Route,
    Timer,
    Zap,
  } from "@lucide/svelte";
  import ContextMenu from "../lib/components/ui/ContextMenu.svelte";
  import IconButton from "../lib/components/ui/IconButton.svelte";
  import type { MenuEntry } from "../lib/components/ui/menu";
  import { fieldClass, labelClass } from "../lib/components/ui/styles";
  import { useEditor } from "../state/editor.svelte";
  import { useProject } from "../state/project.svelte";
  import { atomicSegments } from "../utils/pathTraversal";
  import { tick } from "svelte";
  import { surfaceClass } from "../lib/components/ui/styles";
  import ActionPicker from "./ActionPicker.svelte";
  import {
    actionInfo,
    isAction,
    newCommand,
    summarize,
    withArg,
  } from "./actions";
  import ArgFields from "./ArgFields.svelte";
  import { isGroup } from "./routine";
  import { useRobot } from "./session.svelte";
  import type { ActionStep, GroupType, Step } from "./types";

  const project = useProject();
  const editor = useEditor();
  const robot = useRobot();

  const GROUPS: Record<GroupType, string> = {
    parallel: "Together, wait for all",
    deadline: "Together, until the first one ends",
    race: "Together, until any one ends",
    sequence: "One after another",
  };

  let routine = $derived(project.doc.routine);
  let runningStep = $derived(
    robot.live.running && robot.live.auto === robot.name
      ? robot.live.step
      : undefined,
  );

  /** Rows whose settings are showing, by position ("2.0"). */
  let expanded = $state<Record<string, boolean>>({});
  let menu = $state<{ x: number; y: number; entries: MenuEntry[] } | null>(
    null,
  );

  function change(edit: (routine: Step[]) => void, coalesce?: string) {
    project.apply(
      (doc) => {
        const next = structuredClone(doc.routine);
        edit(next);
        return { ...doc, routine: next };
      },
      { coalesce },
    );
  }

  /** The list a step is in, and where in it. */
  function locate(root: Step[], at: number[]) {
    let list = root;
    for (const i of at.slice(0, -1)) {
      list = (list[i] as Extract<Step, { steps: Step[] }>).steps;
    }
    return { list, index: at[at.length - 1] };
  }

  /** Up or down one place, stepping out of its group at either end. */
  function move(at: number[], by: 1 | -1) {
    expanded = {};
    change((root) => {
      const { list, index } = locate(root, at);
      const to = index + by;
      if (to >= 0 && to < list.length) {
        [list[index], list[to]] = [list[to], list[index]];
      } else if (at.length > 1) {
        const group = locate(root, at.slice(0, -1));
        const [step] = list.splice(index, 1);
        group.list.splice(group.index + (by > 0 ? 1 : 0), 0, step);
      }
    });
  }

  function openMenu(event: MouseEvent, entries: MenuEntry[]) {
    const box = (event.currentTarget as Element).getBoundingClientRect();
    menu = { x: box.left, y: box.bottom + 4, entries };
  }

  /** Where the picker for a subsystem call or command class is, and which group it adds to. */
  let picker = $state<{ x: number; y: number; group: number[] } | null>(null);

  function append(group: number[], step: Step) {
    change((root) => {
      let list = root;
      for (const i of group) {
        list = (list[i] as Extract<Step, { steps: Step[] }>).steps;
      }
      list.push(step);
    });
  }

  /** Everything that can be added, appended to the list at `group`. */
  function addEntries(group: number[], event: MouseEvent): MenuEntry[] {
    const box = (event.currentTarget as Element).getBoundingClientRect();
    const add = (step: Step) => () => append(group, step);
    const found = robot.info?.discovered;
    return [
      ...(robot.info?.commands ?? []).map((def) => ({
        label: def.label,
        run: add(newCommand(def, robot.shared.presets)),
      })),
      ...(found
        ? [
            "separator" as const,
            {
              label: "Call a subsystem or run a command…",
              run: () => (picker = { x: box.left, y: box.bottom + 4, group }),
            },
          ]
        : []),
      "separator",
      { label: "Wait", run: add({ type: "wait", ms: 500 }) },
      { label: "Group", run: add({ type: "parallel", steps: [] }) },
    ];
  }

  function rowEntries(at: number[], step: Step, siblings: Step[]): MenuEntry[] {
    const index = at[at.length - 1];
    const previous = siblings[index - 1];
    const entries: MenuEntry[] = [];
    if (index + 1 < siblings.length) {
      entries.push({
        label: "Do at the same time as the next step",
        run: () =>
          change((root) => {
            const { list, index } = locate(root, at);
            list.splice(index, 2, {
              type: "parallel",
              steps: [list[index], list[index + 1]],
            });
          }),
      });
    }
    if (previous && isGroup(previous)) {
      entries.push({
        label: "Move into the group above",
        run: () =>
          change((root) => {
            const { list, index } = locate(root, at);
            const [moved] = list.splice(index, 1);
            (list[index - 1] as Extract<Step, { steps: Step[] }>).steps.push(
              moved,
            );
          }),
      });
    }
    if (isGroup(step)) {
      entries.push({
        label: "Ungroup",
        run: () =>
          change((root) => {
            const { list, index } = locate(root, at);
            list.splice(index, 1, ...step.steps);
          }),
      });
    }
    // A path's step goes when the path does.
    if (step.type !== "path") {
      if (entries.length) entries.push("separator");
      entries.push({
        label: "Delete",
        danger: true,
        run: () =>
          change((root) => {
            const { list, index } = locate(root, at);
            list.splice(index, 1);
          }),
      });
    }
    return entries;
  }

  /** The panel's blur would trap and clip the menu, so it lives on the page. */
  function onPage(node: HTMLElement) {
    document.body.appendChild(node);
    return { destroy: () => node.remove() };
  }

  function pathName(id: string) {
    const index = project.doc.lines.findIndex((line) => line.id === id);
    const line = project.doc.lines[index];
    return line?.name || `Path ${index + 1}`;
  }

  function selectPath(id: string) {
    const line = project.doc.lines.find((l) => l.id === id);
    if (!line) return;
    if (line.kind === "compound") editor.select([id]);
    else editor.selectPoint(atomicSegments([line])[0].id, 0);
  }

  /** Clicking a step on the field opens its row here. */
  $effect(() => {
    const key = robot.focus;
    if (key === null) return;
    expanded[key] = true;
    tick().then(() =>
      document
        .querySelector(`[data-step="${key}"]`)
        ?.scrollIntoView({ block: "nearest", behavior: "smooth" }),
    );
  });

  function pick(key: string) {
    robot.focus = robot.focus === key ? null : key;
    expanded[key] = !expanded[key];
  }
</script>

{#snippet rows(steps: Step[], path: number[])}
  {#each steps as step, i (i)}
    {@const at = [...path, i]}
    {@const key = at.join(".")}
    {@const entries = rowEntries(at, step, steps)}
    <li
      data-step={key}
      class={[
        "rounded-lg border",
        path.length === 0 && runningStep === i
          ? "border-primary bg-primary/10"
          : robot.focus === key
            ? "border-primary/60 bg-primary/5"
            : "border-border bg-base/60",
      ]}
    >
      <div class="group flex items-center gap-1 py-0.5 pr-0.5 pl-2">
        <span class="shrink-0 text-body [&_svg]:size-3.5">
          {#if step.type === "path"}<Route />
          {:else if step.type === "wait"}<Timer />
          {:else if isAction(step)}<Zap />
          {:else}<Layers />{/if}
        </span>

        {#if step.type === "path"}
          <button
            type="button"
            class="min-w-0 flex-1 truncate py-1 text-left text-sm text-heading"
            onclick={() => selectPath(step.id)}
          >
            Drive: {pathName(step.id)}
          </button>
        {:else if step.type === "wait"}
          <span class="flex-1 text-sm text-heading">Wait</span>
          <input
            class={[fieldClass, "w-20! shrink-0 py-0.5!"]}
            type="number"
            min="0"
            step="100"
            aria-label="Wait in milliseconds"
            value={step.ms}
            oninput={(event) => {
              const ms = Number(event.currentTarget.value);
              if (ms >= 0) {
                change((root) => {
                  const { list, index } = locate(root, at);
                  list[index] = { type: "wait", ms };
                }, `wait.${key}`);
              }
            }}
          />
          <span class="text-xs text-body">ms</span>
        {:else if isAction(step)}
          {@const what = actionInfo(step, robot.info)}
          <button
            type="button"
            class="min-w-0 flex-1 truncate py-1 text-left text-sm text-heading"
            aria-expanded={Boolean(expanded[key])}
            onclick={() => pick(key)}
          >
            {what.label}
            <span class="text-xs text-body">{summarize(what)}</span>
          </button>
        {:else if isGroup(step)}
          <select
            class="min-w-0 flex-1 rounded-md bg-transparent py-1 text-sm font-medium text-heading outline-none"
            aria-label="How the steps in this group run"
            value={step.type}
            onchange={(event) => {
              const type = event.currentTarget.value as GroupType;
              change((root) => {
                const { list, index } = locate(root, at);
                list[index] = { type, steps: step.steps };
              });
            }}
          >
            {#each Object.entries(GROUPS) as [type, label] (type)}
              <option value={type}>{label}</option>
            {/each}
          </select>
        {/if}

        <!-- Only on the row being pointed at, so names have room. -->
        <div class="hidden shrink-0 group-focus-within:flex group-hover:flex">
          <IconButton
            label="Move up"
            size="sm"
            class="w-5!"
            disabled={i === 0 && path.length === 0}
            onclick={() => move(at, -1)}
          >
            <ChevronUp />
          </IconButton>
          <IconButton
            label="Move down"
            size="sm"
            class="w-5!"
            disabled={i === steps.length - 1 && path.length === 0}
            onclick={() => move(at, 1)}
          >
            <ChevronDown />
          </IconButton>
          <IconButton
            label="More"
            size="sm"
            class="w-6!"
            disabled={entries.length === 0}
            onclick={(event) => openMenu(event, entries)}
          >
            <Ellipsis />
          </IconButton>
        </div>
      </div>

      {#if isAction(step) && expanded[key]}
        {@const what = actionInfo(step, robot.info)}
        {#if what.missing}
          <p class="border-t border-border p-2 text-xs text-danger">
            The robot code doesn't have this any more. Delete the step or put
            the code back.
          </p>
        {:else if what.params.length || step.type === "run"}
          <div class="flex flex-col gap-1 border-t border-border p-2">
            <ArgFields
              params={what.params}
              values={what.values}
              onchange={(name, value) =>
                change(
                  (root) => {
                    const { list, index } = locate(root, at);
                    const current = list[index] as ActionStep;
                    list[index] = withArg(
                      current,
                      actionInfo(current, robot.info),
                      name,
                      value,
                    );
                  },
                  `arg.${key}.${name}`,
                )}
            />
            {#if step.type === "run"}
              <label class="grid grid-cols-[1fr_6.5rem] items-center gap-2">
                <span class="text-xs text-body" title="Stop it after this long if it hasn't finished. 0 for never.">
                  Give up after (ms)
                </span>
                <input
                  class={fieldClass}
                  type="number"
                  min="0"
                  step="100"
                  value={step.timeoutMs ?? 0}
                  oninput={(event) => {
                    const ms = Number(event.currentTarget.value);
                    if (!(ms >= 0)) return;
                    change((root) => {
                      const { list, index } = locate(root, at);
                      const run = list[index] as typeof step;
                      list[index] = {
                        ...run,
                        timeoutMs: ms > 0 ? ms : undefined,
                      };
                    }, `timeout.${key}`);
                  }}
                />
              </label>
            {/if}
          </div>
        {:else}
          <p class="border-t border-border p-2 text-xs text-body">
            This one has nothing to set.
          </p>
        {/if}
      {/if}

      {#if isGroup(step)}
        <ol class="flex flex-col gap-1 border-t border-border py-1 pr-1 pl-3">
          {@render rows(step.steps, at)}
          <li>
            <button
              type="button"
              class="flex items-center gap-1 rounded-md px-1 text-xs text-body hover:text-heading [&_svg]:size-3"
              onclick={(event) => openMenu(event, addEntries(at, event))}
            >
              <Plus /> Add to group
            </button>
          </li>
        </ol>
      {/if}
    </li>
  {/each}
{/snippet}

<ol class="flex flex-col gap-1 px-1">
  {@render rows(routine, [])}
</ol>
<button
  type="button"
  class="mx-1 mt-1 flex items-center gap-1.5 rounded-md px-2 py-1 text-xs text-body transition hover:bg-body/10 hover:text-heading [&_svg]:size-3.5"
  onclick={(event) => openMenu(event, addEntries([], event))}
>
  <Plus /> Add step
</button>

<svelte:window
  onpointerdown={(event) => {
    if (picker && !(event.target as Element).closest?.("[data-picker]")) {
      picker = null;
    }
  }}
  onkeydown={(event) => {
    if (event.key === "Escape") picker = null;
  }}
/>

{#if picker}
  {@const where = picker}
  <div use:onPage>
    <div
      data-picker
      class={[
        surfaceClass,
        "fixed z-1000 w-72 bg-surface/95 p-2 shadow-lg",
      ]}
      style={`left: ${Math.min(where.x, window.innerWidth - 300)}px; top: ${Math.min(where.y, window.innerHeight - 140)}px;`}
    >
      <span class={[labelClass, "mb-1 block"]}>Add a step</span>
      <ActionPicker
        onpick={(step) => append(where.group, step)}
        onclose={() => (picker = null)}
      />
    </div>
  </div>
{/if}

{#if menu}
  <div use:onPage>
    <ContextMenu
      x={menu.x}
      y={menu.y}
      entries={menu.entries}
      onClose={() => (menu = null)}
    />
  </div>
{/if}

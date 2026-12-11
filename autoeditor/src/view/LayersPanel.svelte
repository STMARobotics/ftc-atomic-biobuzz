<script lang="ts">
  import { PanelLeft, Plus } from "@lucide/svelte";
  import type { Settings } from "../types";
  import {
    atomicSegments,
    flattenToAtomicSegments,
  } from "../utils/pathTraversal";
  import { optimizeBlocker } from "../lib/optimizer/optimizer";
  import { useEditor } from "../state/editor.svelte";
  import { useProject } from "../state/project.svelte";
  import IconButton from "../lib/components/ui/IconButton.svelte";
  import OptimizeButton from "../lib/components/OptimizeButton.svelte";
  import { surfaceClass } from "../lib/components/ui/styles";
  import PathTree from "./layers/PathTree.svelte";
  import RoutineList from "../robot/RoutineList.svelte";
  import { useRobot } from "../robot/session.svelte";

  interface Props {
    settings: Settings;
    hidden?: boolean;
    onHide: () => void;
    onToggleObstacles?: () => void;
  }

  let {
    settings,
    hidden = false,
    onHide,
  }: Props = $props();

  const project = useProject();
  const editor = useEditor();
  const robot = useRobot();

  let tab = $state<"routine" | "paths">("routine");
  // Clicking a step on the field shows it in the routine.
  $effect(() => {
    if (robot.focus !== null) tab = "routine";
  });
  const tabClass = (on: boolean) =>
    [
      "flex flex-1 items-center justify-center gap-1.5 rounded-lg px-2 py-1 text-xs font-medium transition",
      on
        ? "bg-primary/15 text-heading"
        : "text-body hover:bg-body/10 hover:text-heading",
    ].join(" ");
  let canOptimize = $derived(
    flattenToAtomicSegments(project.doc.startPoint, project.doc.lines).some(
      (segment) => !optimizeBlocker(segment, settings),
    ),
  );
</script>

<aside
  class={[
    surfaceClass,
    "flex min-h-0 flex-col gap-1 overflow-hidden p-2",
    hidden && "pointer-events-none invisible",
  ]}
  aria-label="Routine and paths"
>
  <div class="flex items-center justify-between px-1 pb-1">
    <h2 class="text-sm font-semibold text-heading">{robot.name || "Auto"}</h2>
    <IconButton label="Hide this panel" size="sm" onclick={onHide}>
      <PanelLeft />
    </IconButton>
  </div>

  <div class="flex min-h-0 flex-1 flex-col gap-1 overflow-y-auto">
    {#if robot.problems.length}
      <div
        class="shrink-0 rounded-lg border border-danger/50 bg-danger/10 p-2 text-xs text-heading"
        role="alert"
      >
        <p class="font-semibold text-danger">This auto won't run:</p>
        <ul class="list-disc pl-4">
          {#each robot.problems as problem (problem)}
            <li>{problem}</li>
          {/each}
        </ul>
      </div>
    {/if}
    {#if robot.current?.codeChanged}
      <p class="shrink-0 rounded-lg border border-primary/50 bg-primary/10 p-2 text-xs text-heading">
        The code's version of this auto changed after you edited it here. The
        robot is running your edit. Reset it to get the code's.
      </p>
    {/if}

    <div class="flex shrink-0 gap-1" role="tablist" aria-label="Panel">
      <button
        type="button"
        role="tab"
        aria-selected={tab === "routine"}
        class={tabClass(tab === "routine")}
        onclick={() => (tab = "routine")}
      >
        Routine
        <span class="text-[10px] opacity-70">{project.doc.routine.length}</span>
      </button>
      <button
        type="button"
        role="tab"
        aria-selected={tab === "paths"}
        class={tabClass(tab === "paths")}
        onclick={() => (tab = "paths")}
      >
        Paths
        <span class="text-[10px] opacity-70">
          {atomicSegments(project.doc.lines).length}
        </span>
      </button>
    </div>

    {#if tab === "routine"}
      <RoutineList />
    {:else}
      <div class="flex shrink-0 items-center justify-end gap-1">
        <OptimizeButton
          label={canOptimize
            ? "Optimize all paths"
            : "No path the optimizer can take"}
          size="sm"
          disabled={!canOptimize}
          onclick={() => editor.optimizeAll(settings)}
        />
        <IconButton label="Add path" size="sm" onclick={() => editor.addPath()}>
          <Plus />
        </IconButton>
      </div>
      <PathTree />
    {/if}
  </div>
</aside>

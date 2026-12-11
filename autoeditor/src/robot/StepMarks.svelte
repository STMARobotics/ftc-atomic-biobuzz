<!-- Labels on the field for what the robot does and where: shooting, intaking, waits and path events. -->
<script lang="ts">
  import { actionInfo, summarize } from "./actions";
  import { useRobot } from "./session.svelte";
  import { stepMarks } from "./stepMarks";
  import { useProject } from "../state/project.svelte";

  interface Props {
    /** Field inches to pixels on screen. */
    x: (inches: number) => number;
    y: (inches: number) => number;
  }

  let { x, y }: Props = $props();

  const project = useProject();
  const robot = useRobot();

  let marks = $derived(
    stepMarks(project.doc, (step) => {
      const info = actionInfo(step, robot.info);
      return { label: info.label, values: summarize(info) };
    }),
  );

  /** Marks at about the same spot are stacked so none hides another. */
  let placed = $derived.by(() => {
    const seen: { x: number; y: number; count: number }[] = [];
    return marks.map((mark) => {
      let spot = seen.find(
        (s) => Math.abs(s.x - mark.x) < 4 && Math.abs(s.y - mark.y) < 4,
      );
      if (!spot) seen.push((spot = { x: mark.x, y: mark.y, count: 0 }));
      return { mark, stack: spot.count++ };
    });
  });

  let runningTop = $derived(
    robot.live.running && robot.live.auto === robot.name
      ? robot.live.step
      : undefined,
  );

  const colors = {
    action: "bg-primary text-white",
    event: "bg-amber-500 text-black",
    wait: "bg-surface text-heading border border-border",
  };
</script>

<div class="pointer-events-none absolute inset-0 z-35" aria-label="Steps">
  {#each placed as { mark, stack } (mark.order)}
    {@const focused = robot.focus === mark.focusKey}
    {@const running = runningTop !== undefined && mark.focusKey.split(".")[0] === String(runningTop)}
    <span
      class="absolute size-1.5 -translate-x-1/2 -translate-y-1/2 rounded-full bg-heading/70"
      style={`left: ${x(mark.x)}px; top: ${y(mark.y)}px;`}
    ></span>
    <button
      type="button"
      title={mark.detail}
      class={[
        "pointer-events-auto absolute flex -translate-x-1/2 items-center gap-1 rounded-full px-1.5 py-0.5 text-[10px] leading-none font-medium whitespace-nowrap shadow transition",
        colors[mark.kind],
        focused && "ring-2 ring-heading",
        running && "ring-2 ring-green-500",
      ]}
      style={`left: ${x(mark.x)}px; top: ${y(mark.y) - 8 - stack * 18}px; transform: translate(-50%, -100%);`}
      onclick={() =>
        (robot.focus = robot.focus === mark.focusKey ? null : mark.focusKey)}
    >
      {mark.label}
    </button>
  {/each}
</div>

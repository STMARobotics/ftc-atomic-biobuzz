<!-- Ties a point to a shared one, and can set it to where the robot is. -->
<script lang="ts">
  import { LocateFixed } from "@lucide/svelte";
  import Button from "../lib/components/ui/Button.svelte";
  import { fieldClass } from "../lib/components/ui/styles";
  import { promptDialog } from "../lib/dialog";
  import type { BasePoint } from "../types";
  import { useRobot } from "./session.svelte";

  interface Props {
    point: BasePoint;
    disabled?: boolean;
    onchange: (patch: Partial<BasePoint> & { headingDeg?: number }) => void;
    /** Whether "use robot position" should set the heading too. */
    withHeading?: boolean;
  }

  let { point, disabled = false, onchange, withHeading = false }: Props =
    $props();

  const robot = useRobot();
  let names = $derived(Object.keys(robot.shared.points));

  async function pick(select: HTMLSelectElement) {
    const value = select.value;
    if (value === "") {
      onchange({ link: undefined });
      return;
    }
    if (value !== "+") {
      const { x, y } = robot.shared.points[value];
      onchange({ link: value, x, y });
      return;
    }
    select.value = point.link ?? "";
    const name = await promptDialog({
      title: "New shared point",
      value: "",
      placeholder: "Flower",
      hint: "Every auto that uses this point moves when it does.",
      confirmLabel: "Create",
      validate: (input) =>
        !input.trim()
          ? "Give it a name."
          : names.includes(input.trim())
            ? "There's already a point with that name."
            : null,
    });
    if (!name) return;
    const { x, y } = point;
    robot.editShared((shared) => (shared.points[name.trim()] = { x, y }));
    onchange({ link: name.trim() });
  }

  function useRobotPosition() {
    const pose = robot.robotPose;
    if (!pose) return;
    onchange({
      x: pose.x,
      y: pose.y,
      ...(withHeading ? { headingDeg: pose.headingDeg } : {}),
    });
  }
</script>

<div class="flex items-center gap-1.5">
  <select
    class={fieldClass}
    aria-label="Shared point"
    value={point.link ?? ""}
    {disabled}
    onchange={(event) => void pick(event.currentTarget)}
  >
    <option value="">Not a shared point</option>
    {#each names as name (name)}
      <option value={name}>Shared: {name}</option>
    {/each}
    {#if point.link && !names.includes(point.link)}
      <option value={point.link}>{point.link} (missing)</option>
    {/if}
    <option value="+">Save as a shared point…</option>
  </select>
  <Button
    size="sm"
    disabled={disabled || !robot.robotPose}
    title={robot.robotPose
      ? "Move this point to where the robot is now"
      : "Run an OpMode to use the robot's position"}
    onclick={useRobotPosition}
  >
    <LocateFixed class="size-3.5" /> Robot
  </Button>
</div>

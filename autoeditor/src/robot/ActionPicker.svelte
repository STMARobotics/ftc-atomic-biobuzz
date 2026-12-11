<!-- Pick something for the robot to do: a registered action, a subsystem method or a command class. -->
<script lang="ts">
  import Button from "../lib/components/ui/Button.svelte";
  import { fieldClass } from "../lib/components/ui/styles";
  import { callLabel, newCall, newCommand, newRun, words } from "./actions";
  import { useRobot } from "./session.svelte";
  import type { ActionStep } from "./types";

  interface Props {
    /** Only things that happen at once (for partway along a path). */
    instant?: boolean;
    onpick: (step: ActionStep) => void;
    onclose?: () => void;
  }

  let { instant = false, onpick, onclose }: Props = $props();

  const robot = useRobot();

  let commands = $derived(
    (robot.info?.commands ?? []).filter((c) => !instant || c.instant),
  );
  let subsystems = $derived(robot.info?.discovered?.subsystems ?? []);
  let classes = $derived(instant ? [] : (robot.info?.discovered?.commands ?? []));
  let choice = $state("");

  function make(value: string): ActionStep | null {
    const [kind, a, b] = value.split("|");
    if (kind === "cmd") {
      const def = commands.find((c) => c.name === a);
      return def ? newCommand(def, robot.shared.presets) : null;
    }
    if (kind === "call") {
      const call = subsystems
        .find((s) => s.name === a)
        ?.calls.find((c) => c.method === b);
      return call ? newCall(a, call) : null;
    }
    const cmd = classes.find((c) => c.name === a);
    return cmd ? newRun(cmd) : null;
  }

  function add() {
    const step = make(choice);
    if (!step) return;
    onpick(step);
    onclose?.();
  }
</script>

<div class="flex flex-col gap-2">
  <select class={fieldClass} aria-label="What the robot does" bind:value={choice}>
    <option value="" disabled>Pick something…</option>
    {#if commands.length}
      <optgroup label="Robot actions">
        {#each commands as command (command.name)}
          <option value={`cmd|${command.name}`}>{command.label}</option>
        {/each}
      </optgroup>
    {/if}
    {#each subsystems as subsystem (subsystem.name)}
      <optgroup label={`${words(subsystem.name)} (${subsystem.type})`}>
        {#each subsystem.calls as call (call.method)}
          <option value={`call|${subsystem.name}|${call.method}`}>
            {callLabel(subsystem.name, call.name)}
            {call.params.length > 1 ? ` (${call.params.length} values)` : ""}
          </option>
        {/each}
      </optgroup>
    {/each}
    {#if classes.length}
      <optgroup label="Command classes">
        {#each classes as command (command.name)}
          <option value={`run|${command.name}`}>{command.label}</option>
        {/each}
      </optgroup>
    {/if}
  </select>
  <div class="flex justify-end gap-1">
    {#if onclose}
      <Button size="sm" variant="ghost" onclick={onclose}>Cancel</Button>
    {/if}
    <Button size="sm" disabled={!choice} onclick={add}>Add</Button>
  </div>
</div>

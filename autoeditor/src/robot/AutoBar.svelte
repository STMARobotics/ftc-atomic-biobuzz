<!-- Which auto is open, and whether the robot has the latest changes. -->
<script lang="ts">
  import { Copy, Plus, RotateCcw, Trash2 } from "@lucide/svelte";
  import Button from "../lib/components/ui/Button.svelte";
  import IconButton from "../lib/components/ui/IconButton.svelte";
  import { checkboxClass, fieldClass } from "../lib/components/ui/styles";
  import { useRobot } from "./session.svelte";

  const robot = useRobot();

  let status = $derived.by(() => {
    if (!robot.online) {
      return { text: "Can't reach the robot", tone: "text-danger" };
    }
    if (robot.saveError) {
      return { text: `Not saved: ${robot.saveError}`, tone: "text-danger" };
    }
    if (robot.saving) return { text: "Saving…", tone: "text-body" };
    if (robot.dirty) return { text: "Not saved yet", tone: "text-primary" };
    if (robot.problems.length) {
      return { text: "Saved, but it won't run", tone: "text-danger" };
    }
    return { text: "Saved on the robot", tone: "text-body" };
  });
</script>

<div class="flex min-w-0 items-center gap-1.5">
  <select
    class={[fieldClass, "w-52! font-medium"]}
    aria-label="Auto"
    value={robot.name}
    disabled={!robot.online}
    onchange={(event) => {
      const select = event.currentTarget;
      const name = select.value;
      select.value = robot.name;
      void robot.open(name);
    }}
  >
    {#each robot.info?.autos ?? [] as auto (auto.name)}
      <option value={auto.name}>
        {auto.name}{auto.problems.length ? " (broken)" : auto.edited ? " (edited)" : ""}
      </option>
    {/each}
  </select>
  <IconButton label="New auto" onclick={() => void robot.newAuto()}>
    <Plus />
  </IconButton>
  <IconButton label="Duplicate this auto" onclick={() => void robot.duplicate()}>
    <Copy />
  </IconButton>
  {#if robot.current?.inCode}
    <IconButton
      label="Reset to the code's version"
      disabled={!robot.current.edited}
      onclick={() => void robot.deleteOrReset()}
    >
      <RotateCcw />
    </IconButton>
  {:else}
    <IconButton
      label="Delete this auto"
      disabled={!robot.current}
      onclick={() => void robot.deleteOrReset()}
    >
      <Trash2 />
    </IconButton>
  {/if}

  <span class={["truncate pl-1 text-xs", status.tone]} role="status">
    {status.text}
  </span>

  <label class="flex items-center gap-1.5 pl-2 text-xs text-body">
    <input type="checkbox" class={checkboxClass} bind:checked={robot.liveSave} />
    Live
  </label>
  {#if !robot.liveSave}
    <Button
      size="sm"
      variant="primary"
      disabled={!robot.dirty}
      onclick={() => void robot.save()}
    >
      Save
    </Button>
  {/if}

  {#if robot.live.running}
    <span
      class="ml-2 flex items-center gap-1.5 truncate rounded-full bg-primary/10 px-2.5 py-1 text-xs text-primary"
    >
      <span class="size-1.5 shrink-0 rounded-full bg-primary"></span>
      {robot.live.opMode?.replaceAll("_", " ")}
    </span>
  {/if}
</div>

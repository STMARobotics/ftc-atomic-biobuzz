<!-- Values every auto shares: tune one here and they all change. -->
<script lang="ts">
  import { Plus, RotateCcw, X } from "@lucide/svelte";
  import IconButton from "../lib/components/ui/IconButton.svelte";
  import PanelSection from "../lib/components/ui/PanelSection.svelte";
  import { fieldClass } from "../lib/components/ui/styles";
  import { confirmDialog, promptDialog } from "../lib/dialog";
  import { linkedPoints } from "./routine";
  import { useProject } from "../state/project.svelte";
  import ArgFields from "./ArgFields.svelte";
  import { useRobot } from "./session.svelte";
  import type { PresetTypeDef } from "./types";

  const project = useProject();
  const robot = useRobot();

  let points = $derived(Object.entries(robot.shared.points));
  let usedHere = $derived(new Set(linkedPoints(project.doc).map((p) => p.link)));

  async function addPreset(type: PresetTypeDef) {
    const existing = Object.keys(robot.shared.presets[type.name] ?? {});
    const name = await promptDialog({
      title: `New ${type.label.toLowerCase()}`,
      value: "",
      confirmLabel: "Create",
      validate: (input) =>
        !input.trim()
          ? "Give it a name."
          : existing.includes(input.trim())
            ? "That name is taken."
            : null,
    });
    if (!name) return;
    robot.editShared((shared) => {
      shared.presets[type.name] ??= {};
      shared.presets[type.name][name.trim()] = Object.fromEntries(
        type.fields.map((field) => [field.name, Number(field.default)]),
      );
    });
  }

  async function removePreset(type: string, name: string) {
    const confirmed = await confirmDialog({
      title: `Delete ${name}?`,
      message: "Any auto that uses it will stop working until you pick another.",
      confirmLabel: "Delete",
      danger: true,
    });
    if (confirmed) {
      robot.editShared((shared) => delete shared.presets[type][name]);
    }
  }

  async function removePoint(name: string) {
    const confirmed = await confirmDialog({
      title: `Delete the shared point ${name}?`,
      message: "Any auto that uses it will stop working until you unlink it.",
      confirmLabel: "Delete",
      danger: true,
    });
    if (confirmed) robot.editShared((shared) => delete shared.points[name]);
  }
</script>

{#each robot.info?.presetTypes ?? [] as type (type.name)}
  <PanelSection title={`${type.label} presets`}>
    {#snippet actions()}
      <IconButton
        label={`New ${type.label.toLowerCase()}`}
        size="sm"
        onclick={() => void addPreset(type)}
      >
        <Plus />
      </IconButton>
    {/snippet}
    <div class="flex flex-col gap-1.5 px-1">
      {#each Object.entries(robot.shared.presets[type.name] ?? {}) as [name, values] (name)}
        <div class="rounded-lg border border-border bg-base/60 p-2">
          <div class="flex items-center justify-between pb-1">
            <span class="text-sm font-medium text-heading">{name}</span>
            <IconButton
              label={`Delete ${name}`}
              size="sm"
              class="hover:text-danger!"
              onclick={() => void removePreset(type.name, name)}
            >
              <X />
            </IconButton>
          </div>
          <ArgFields
            params={type.fields}
            {values}
            onchange={(field, value) =>
              robot.editShared(
                (shared) =>
                  (shared.presets[type.name][name][field] = Number(value)),
              )}
          />
        </div>
      {:else}
        <p class="text-xs text-body">None yet.</p>
      {/each}
    </div>
  </PanelSection>
{/each}

{#if robot.info?.settings.length}
  <PanelSection title="Auto settings">
    <div class="px-1">
      <ArgFields
        params={robot.info.settings}
        values={robot.shared.settings}
        onchange={(name, value) =>
          robot.editShared(
            (shared) => (shared.settings[name] = Number(value)),
          )}
      />
    </div>
  </PanelSection>
{/if}

<PanelSection title="Shared points" count={points.length}>
  <div class="flex flex-col gap-1.5 px-1">
    {#each points as [name, point] (name)}
      <div class="grid grid-cols-[1fr_1fr_auto] items-center gap-1">
        <span
          class="col-span-3 truncate text-xs text-heading"
          title={usedHere.has(name) ? `${name} (used in this auto)` : name}
        >
          {name}{usedHere.has(name) ? " (in this auto)" : ""}
        </span>
        {#each ["x", "y"] as const as axis (axis)}
          <input
            class={[fieldClass, "px-1.5!"]}
            type="number"
            step="0.5"
            aria-label={`${name} ${axis.toUpperCase()}`}
            value={Number(point[axis].toFixed(2))}
            oninput={(event) => {
              const value = parseFloat(event.currentTarget.value);
              if (!Number.isNaN(value)) {
                robot.editShared(
                  (shared) => (shared.points[name][axis] = value),
                );
              }
            }}
          />
        {/each}
        <IconButton
          label={`Delete ${name}`}
          size="sm"
          class="hover:text-danger!"
          onclick={() => void removePoint(name)}
        >
          <X />
        </IconButton>
      </div>
    {:else}
      <p class="text-xs text-body">
        Select a path and pick "Save as a shared point".
      </p>
    {/each}
  </div>
</PanelSection>

{#if robot.info?.sharedEdited}
  <button
    type="button"
    class="flex items-center gap-1.5 self-start rounded-md px-2 py-1 text-xs text-body transition hover:bg-body/10 hover:text-heading [&_svg]:size-3.5"
    onclick={() => void robot.resetShared()}
  >
    <RotateCcw /> Reset shared values to the code's
  </button>
{/if}

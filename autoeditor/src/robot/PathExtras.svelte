<!-- Drive speed and "do this partway along" events for a path or group. -->
<script lang="ts">
  import { Plus, X } from "@lucide/svelte";
  import Button from "../lib/components/ui/Button.svelte";
  import IconButton from "../lib/components/ui/IconButton.svelte";
  import { fieldClass, labelClass } from "../lib/components/ui/styles";
  import { updatePathById } from "../model/commands";
  import { useProject } from "../state/project.svelte";
  import type { Path } from "../types";
  import ActionPicker from "./ActionPicker.svelte";
  import { actionInfo, newCommand, withArg } from "./actions";
  import ArgFields from "./ArgFields.svelte";
  import { useRobot } from "./session.svelte";
  import type { CallStep, CommandStep, PathEvent } from "./types";

  interface Props {
    path: Path;
  }

  let { path }: Props = $props();

  const project = useProject();
  const robot = useRobot();

  /** Events belong to whole paths, not the pieces inside a group. */
  let isTopLevel = $derived(
    project.doc.lines.some((line) => line.id === path.id),
  );
  let instant = $derived(
    (robot.info?.commands ?? []).filter((command) => command.instant),
  );
  let events = $derived(path.events ?? []);
  /** The event whose "add an action" picker is open. */
  let adding = $state<number | null>(null);

  function setSpeed(percent: number | null) {
    project.apply(
      updatePathById(path.id, (p) => ({
        ...p,
        speed:
          percent === null || percent >= 100
            ? undefined
            : Math.max(5, percent) / 100,
      })),
      { coalesce: `${path.id}.speed` },
    );
  }

  function change(edit: (events: PathEvent[]) => void, coalesce?: string) {
    project.apply(
      updatePathById(path.id, (p) => {
        const next = structuredClone(p.events ?? []);
        edit(next);
        return { ...p, events: next.length ? next : undefined };
      }),
      { coalesce: coalesce && `${path.id}.${coalesce}` },
    );
  }

  const newStep = (): CommandStep | CallStep =>
    instant[0]
      ? newCommand(instant[0], robot.shared.presets)
      : { type: "command", name: "", args: {} };
</script>

<label class="flex flex-col gap-1">
  <span class={labelClass}>Drive speed (%)</span>
  <input
    class={fieldClass}
    type="number"
    min="5"
    max="100"
    step="5"
    placeholder="100"
    value={path.speed === undefined ? "" : Math.round(path.speed * 100)}
    onchange={(event) =>
      setSpeed(
        event.currentTarget.value === ""
          ? null
          : Number(event.currentTarget.value),
      )}
  />
</label>

{#if isTopLevel}
  <div class="flex flex-col gap-1.5">
    <div class="flex items-center justify-between">
      <span class={labelClass}>On the way</span>
      <Button
        size="sm"
        variant="ghost"
        disabled={instant.length === 0}
        onclick={() =>
          change((list) =>
            list.push({ when: "fromStart", value: 6, steps: [newStep()] }),
          )}
      >
        <Plus class="size-3.5" /> Event
      </Button>
    </div>

    {#each events as event, i (i)}
      <div
        class="flex flex-col gap-1.5 rounded-lg border border-border bg-base/60 p-2"
      >
        <div class="flex items-center gap-1.5">
          <input
            class={[fieldClass, "w-20! shrink-0"]}
            type="number"
            min="0"
            step="1"
            aria-label="Distance"
            value={event.when === "fraction"
              ? Math.round(event.value * 100)
              : event.value}
            oninput={(e) => {
              const value = parseFloat(e.currentTarget.value);
              if (Number.isNaN(value) || value < 0) return;
              change(
                (list) => {
                  list[i].value =
                    list[i].when === "fraction"
                      ? Math.min(value, 100) / 100
                      : value;
                },
                `event.${i}`,
              );
            }}
          />
          <select
            class={fieldClass}
            aria-label="Measured from"
            value={event.when}
            onchange={(e) => {
              const when = e.currentTarget.value as PathEvent["when"];
              change((list) => {
                list[i].value =
                  when === "fraction"
                    ? 0.5
                    : list[i].when === "fraction"
                      ? 6
                      : list[i].value;
                list[i].when = when;
              });
            }}
          >
            <option value="fromStart">inches after the start</option>
            <option value="fromEnd">inches before the end</option>
            <option value="fraction">% of the way</option>
          </select>
          <IconButton
            label="Delete event"
            size="sm"
            class="hover:text-danger!"
            onclick={() => change((list) => list.splice(i, 1))}
          >
            <X />
          </IconButton>
        </div>

        {#each event.steps as step, j (j)}
          {@const what = actionInfo(step, robot.info)}
          <div class="flex flex-col gap-1">
            <div class="flex items-center gap-1.5">
              <span class="min-w-0 flex-1 truncate text-sm text-heading">
                {what.label}
              </span>
              {#if event.steps.length > 1}
                <IconButton
                  label="Remove action"
                  size="sm"
                  onclick={() => change((list) => list[i].steps.splice(j, 1))}
                >
                  <X />
                </IconButton>
              {/if}
            </div>
            {#if what.missing}
              <p class="text-xs text-danger">
                The robot code doesn't have this any more.
              </p>
            {:else if what.params.length}
              <ArgFields
                params={what.params}
                values={what.values}
                onchange={(name, value) =>
                  change(
                    (list) => {
                      const target = list[i].steps[j];
                      list[i].steps[j] = withArg(
                        target,
                        actionInfo(target, robot.info),
                        name,
                        value,
                      ) as typeof target;
                    },
                    `event.${i}.${j}.${name}`,
                  )}
              />
            {/if}
          </div>
        {/each}
        {#if adding === i}
          <ActionPicker
            instant
            onpick={(step) =>
              change((list) =>
                list[i].steps.push(step as PathEvent["steps"][number]),
              )}
            onclose={() => (adding = null)}
          />
        {:else}
          <button
            type="button"
            class="self-start text-xs text-body hover:text-heading"
            onclick={() => (adding = i)}
          >
            + another action
          </button>
        {/if}
      </div>
    {/each}
  </div>
{/if}

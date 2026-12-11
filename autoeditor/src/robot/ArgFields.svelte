<script lang="ts">
  import { checkboxClass, fieldClass } from "../lib/components/ui/styles";
  import { useRobot } from "./session.svelte";
  import type { Args, ParamDef } from "./types";

  interface Props {
    params: ParamDef[];
    values?: Args;
    onchange: (name: string, value: number | boolean | string) => void;
  }

  let { params, values, onchange }: Props = $props();

  const robot = useRobot();
</script>

<div class="flex flex-col gap-1">
  {#each params as param (param.name)}
    {@const value = values?.[param.name] ?? param.default}
    <label class="grid grid-cols-[1fr_6.5rem] items-center gap-2">
      <span class="text-xs text-body">{param.label}</span>
      {#if param.type === "bool"}
        <input
          type="checkbox"
          class={checkboxClass}
          checked={value === true}
          onchange={(event) =>
            onchange(param.name, event.currentTarget.checked)}
        />
      {:else if param.type === "preset"}
        {@const names = Object.keys(
          robot.shared.presets[param.presetType ?? ""] ?? {},
        )}
        <select
          class={fieldClass}
          {value}
          onchange={(event) => onchange(param.name, event.currentTarget.value)}
        >
          {#if !names.includes(String(value))}
            <option {value}>{value ? `${value} (missing)` : "Pick one"}</option>
          {/if}
          {#each names as name (name)}
            <option value={name}>{name}</option>
          {/each}
        </select>
      {:else if param.type === "choice"}
        <select
          class={fieldClass}
          {value}
          onchange={(event) => onchange(param.name, event.currentTarget.value)}
        >
          {#each param.options ?? [] as option (option)}
            <option value={option}>{option}</option>
          {/each}
        </select>
      {:else if param.type === "text"}
        <input
          class={fieldClass}
          type="text"
          {value}
          oninput={(event) => onchange(param.name, event.currentTarget.value)}
        />
      {:else}
        <input
          class={fieldClass}
          type="number"
          step={param.whole ? 1 : "any"}
          {value}
          oninput={(event) => {
            const number = parseFloat(event.currentTarget.value);
            if (!Number.isNaN(number)) onchange(param.name, number);
          }}
        />
      {/if}
    </label>
  {/each}
</div>

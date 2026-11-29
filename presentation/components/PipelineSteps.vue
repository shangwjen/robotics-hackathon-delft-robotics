<script setup lang="ts">
// Step strip shown on each pipeline slide; `active` is 1-based. Styled as bricks in the team colours.
defineProps<{ active?: number }>()
const steps = ['Assess', 'Plan', 'Target', 'Go to pick', 'Wrist align', 'Pick & lift', 'Travel & place']
</script>

<template>
  <div class="steps">
    <div v-for="(s, i) in steps" :key="s" class="step" :class="{ on: active === i + 1, done: active && i + 1 < active }">
      <span class="n">{{ i + 1 }}</span>{{ s }}
    </div>
  </div>
</template>

<style scoped>
.steps { display: flex; gap: 5px; margin: -4px 0 14px; }
.step { flex: 1; font-size: 11px; line-height: 1; padding: 7px 8px; border-radius: 4px; background: #E8EEF8; color: #6f7f99; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
.step .n { font-weight: 700; margin-right: 5px; }
.step.done { background: #4779CC; color: #fff; }
.step.on { background: #183E87; color: #fff; }
</style>

<!-- Small Delft Robotics brick mark plus TU Delft and TNO on every slide except the title (which shows the full logos). -->
<script setup lang="ts">
import { useNav } from '@slidev/client'
const { currentPage } = useNav()
</script>

<template>
  <footer v-if="currentPage > 1" class="foot">
    <span class="bar"><i class="b1" /><i class="b2" /><i class="b3" /></span>
    <span class="txt">Delft Robotics · Built to pick. Made to pave.</span>
    <span class="num">{{ currentPage }}</span>
    <img src="/logos/tudelft.png" alt="TU Delft" class="partner" />
    <img src="/logos/tno.png" alt="TNO" class="partner tno" />
    <img src="/logos/delft-robotics-bricks.svg" alt="Delft Robotics" class="mark" />
  </footer>
</template>

<style scoped>
.foot { position: absolute; left: 0; right: 0; bottom: 0; height: 34px; padding: 0 18px 0 24px; display: flex; align-items: center; gap: 12px; font-size: 11px; color: #6f7f99; }
.bar { display: flex; gap: 3px; }
.bar i { display: block; height: 6px; border-radius: 2px; }
.b1 { width: 10px; background: #4779CC; } .b2 { width: 22px; background: #183E87; } .b3 { width: 10px; background: #4779CC; }
.txt { flex: 1; }
.num { font-variant-numeric: tabular-nums; color: #142C57; font-weight: 600; }
.mark { height: 26px; }
.partner { height: 13px; opacity: 0.9; }
.partner.tno { height: 20px; margin-left: -6px; }
</style>

<script setup>
// 禁行线：人工在地图上画的"墙"。规划时当障碍：路线绕开，线另一侧的目标 / 边界去不了。用来圈定采集或行驶范围。
// 只影响自主行驶的规划；避障不认它，人工遥控照样能穿过。
defineProps({
  fences: { type: Array, default: () => [] },   // [{ id, a: [x, y], b: [x, y] }]
  drawing: { type: Boolean, default: false },
  disabled: { type: Boolean, default: false },
  hint: { type: String, default: '' },
})
defineEmits(['toggle', 'remove', 'clear'])
const len = f => Math.hypot(f.b[0] - f.a[0], f.b[1] - f.a[1])
</script>

<template>
  <div class="fence">
    <div class="head">
      <b>禁行线</b>
      <span class="muted small">{{ fences.length ? `${fences.length} 条` : '没有' }}</span>
      <span class="grow" />
      <button :class="{ active: drawing }" :disabled="disabled" @click="$emit('toggle')">{{ drawing ? '结束画线' : '画禁行线' }}</button>
    </div>
    <div class="muted small">
      <template v-if="drawing">在地图上按下、拖到另一端松开，就是一道墙；可以连续画多条。</template>
      <template v-else>{{ hint || '在地图上画线当墙：自主行驶不会越过，线另一侧不会去。人工遥控不受限。' }}</template>
    </div>
    <div v-if="fences.length" class="list">
      <div v-for="f in fences" :key="f.id" class="item">
        <i class="sw" /><span class="num">线 {{ f.id }}</span>
        <span class="muted small num">长 {{ len(f).toFixed(1) }} m</span>
        <span class="grow" />
        <button class="del" @click="$emit('remove', f.id)">删除</button>
      </div>
      <button v-if="fences.length > 1" class="del all" @click="$emit('clear')">全部清空</button>
    </div>
  </div>
</template>

<style scoped>
.fence { display: flex; flex-direction: column; gap: 6px; font-size: 13px; }
.head, .item { display: flex; align-items: center; gap: 8px; }
.grow { flex: 1; }
.small { font-size: 12px; }
.list { display: flex; flex-direction: column; gap: 4px; }
.sw { width: 14px; height: 4px; border-radius: 2px; background: #e879f9; display: inline-block; }
button {
  border: 1px solid var(--line); background: transparent; color: var(--text); border-radius: 8px;
  padding: 6px 12px; cursor: pointer; font-size: 13px;
}
button:disabled { opacity: 0.4; cursor: not-allowed; }
button.active { background: #c026d3; color: #fff; border-color: #c026d3; }
button.del { padding: 2px 10px; font-size: 12px; }
button.all { align-self: flex-end; color: var(--stop); border-color: var(--stop); }
</style>

<script setup>
// 避障限制的来源：前进 / 转向各一行，标出是雷达还是超声波在限制、限到多少、离障碍多远。
// limit 是 7011 避障（web/safety.py 的 Safety.last）的明细；7011 还是旧代码时没有来源字段，就只显示原因文字。
import { computed } from 'vue'
const props = defineProps({ limit: { type: Object, default: null }, reason: { type: String, default: '' } })
const US = { FRONT_LEFT: '前左', FRONT_RIGHT: '前右', LEFT_LEFT: '左左', LEFT_RIGHT: '左右',
  BACK_LEFT: '后左', BACK_RIGHT: '后右', RIGHT_LEFT: '右左', RIGHT_RIGHT: '右右' }
const rows = computed(() => {
  const l = props.limit
  if (!l || l.lin_src === undefined) return null
  const out = []
  if (l.lin_src === 'stale') return [{ what: '运动', act: '禁止', stop: true, src: '数据中断', kind: 'stale', detail: l.reason }]
  if (l.lin_src) {
    const us = l.lin_src === 'us'
    out.push({ what: '前进', stop: l.lin_scale === 0, act: l.lin_scale === 0 ? '停车' : `减速到 ${Math.round(l.lin_scale * 100)}%`,
      src: us ? '超声波' : '雷达', kind: l.lin_src,
      detail: us ? `${US[l.us_name] || l.us_name} ${Number(l.us_gap).toFixed(2)} m（小于 0.30 m 停车）`
        : `运动方向上离车身 ${Number(l.lidar_gap).toFixed(2)} m（小于 0.25 m 停车）` })
  }
  if (l.rot_src) {
    const us = l.rot_src === 'us'
    out.push({ what: '转向', stop: l.rot_scale === 0, act: l.rot_scale === 0 ? '禁止' : `减慢到 ${Math.round(l.rot_scale * 100)}%`,
      src: us ? '超声波' : '雷达', kind: l.rot_src,
      detail: us ? `${US[l.us_min_name] || l.us_min_name} ${Number(l.us_min).toFixed(2)} m（小于 0.15 m 禁止转向）`
        : `障碍离车身扫过的圆 ${Number(l.rot_clear).toFixed(2)} m（小于 0.08 m 禁止，小于 0.25 m 减慢）` })
  }
  return out
})
</script>

<template>
  <!-- 固定两行高：有没有避障提示、提示几行、文字多长，卡片高度都不变（页面不跳） -->
  <div class="lim">
    <template v-if="rows">
      <div v-for="r in rows" :key="r.what" class="row" :title="`${r.what} ${r.act} · ${r.src} · ${r.detail}`">
        <span class="what">{{ r.what }}</span>
        <span class="act" :class="{ stop: r.stop }">{{ r.act }}</span>
        <span class="src" :class="r.kind">{{ r.src }}</span>
        <span class="detail">{{ r.detail }}</span>
      </div>
    </template>
    <div v-else-if="reason" class="row plain" :title="`避障：${reason}`">避障：{{ reason }}</div>
  </div>
</template>

<style scoped>
.lim { display: flex; flex-direction: column; gap: 3px; font-size: 12px; height: 43px; overflow: hidden; }
.row { display: flex; align-items: center; gap: 6px; height: 20px; flex-shrink: 0; white-space: nowrap; min-width: 0; }
.what, .act, .src { flex-shrink: 0; }
.what { color: var(--muted); }
.act { font-weight: 600; color: var(--warn); }
.act.stop { color: var(--stop); }
.src { padding: 0 7px; border-radius: 9px; color: #fff; font-weight: 600; background: #2563eb; line-height: 18px; }
.src.us { background: #9333ea; }
.src.stale { background: var(--stop); }
.detail { color: var(--muted); overflow: hidden; text-overflow: ellipsis; min-width: 0; }
.plain { color: var(--warn); overflow: hidden; text-overflow: ellipsis; display: block; line-height: 20px; }
</style>

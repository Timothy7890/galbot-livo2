<script setup>
// 自主建图状态：阶段、说明、用时与进度；完成后显示停止录制倒计时与取消按钮
import LimitBadges from './LimitBadges.vue'

defineProps({ explore: { type: Object, default: null } })
defineEmits(['cancel-stop'])

const STATE = {
  idle: '未进入', spin: '原地环视', explore: '探索中', home: '返回起点', countdown: '已完成', error: '已退出（异常）',
}
// 跟随方式（explorer.py 的 mode）
const MODE = { turn: '原地转向', shift: '转向受限 · 平移行进', door_align: '门前对正', door: '穿门' }
const mmss = s => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`
</script>

<template>
  <div class="card exp">
    <div class="title">
      自主建图
      <span v-if="explore" class="tag" :class="explore.state">{{ STATE[explore.state] || explore.state }}</span>
      <span v-if="explore?.mode && MODE[explore.mode]" class="tag mode">{{ MODE[explore.mode] }}</span>
      <span v-if="explore?.dry_run" class="tag dry">只算不动</span>
      <span v-if="!explore" class="muted">连接中…</span>
    </div>
    <template v-if="explore">
      <!-- 说明与避障提示各占固定高度，内容变化时下面的相机画面不上下跳 -->
      <div class="msg" :title="explore.msg">{{ explore.msg }}</div>
      <div v-if="explore.teleop_msg" class="err fixed" :title="explore.teleop_msg">{{ explore.teleop_msg }}</div>
      <LimitBadges v-else class="lim" :limit="explore.limit" :reason="explore.limit_reason || ''" />
      <button v-if="explore.stop_in != null" class="cancel" @click="$emit('cancel-stop')">
        取消自动停止（{{ mmss(explore.stop_in) }} 后停止录制）
      </button>
      <div class="meta muted num">
        <template v-if="explore.enabled">用时 {{ mmss(explore.elapsed_s) }} / {{ explore.time_limit_min }} 分 · </template>
        策略 {{ explore.strategies?.[explore.strategy] || explore.strategy }}
        <template v-if="explore.region_switches != null"> · 换区 {{ explore.region_switches }} 次</template> ·
        已到达边界 {{ explore.goals_done }} 处 · 剩余 {{ explore.frontiers.length }} 处
        <template v-if="explore.blacklist.length"> · 拉黑 {{ explore.blacklist.length }} 处</template>
        · 限速 {{ explore.v_max }} m/s
        <template v-if="explore.cmd_ms_p90 != null"> · 指令耗时 {{ explore.cmd_ms_p90 }} ms</template>
        <span v-if="explore.cmd_timeouts" class="err-inline"> · 超时 {{ explore.cmd_timeouts }} 次</span>
      </div>
    </template>
    <div v-if="$slots.default" class="extra"><slot /></div>
  </div>
</template>

<style scoped>
.exp { padding: 12px; }
.title { font-weight: 600; display: flex; gap: 8px; align-items: center; margin-bottom: 6px; }
.tag { font-size: 12px; font-weight: 500; padding: 1px 8px; border-radius: 10px; background: #2563eb; color: #fff; }
.tag.idle { background: var(--line); color: var(--text); }
.tag.countdown { background: var(--go); }
.tag.error { background: var(--stop); }
.tag.home { background: var(--warn); }
.tag.dry { background: #7c3aed; }
.tag.mode { background: #0891b2; }
.lim { margin-top: 4px; }
.msg {
  font-size: 13px; line-height: 1.5; height: 3em; overflow: hidden;
  display: -webkit-box; -webkit-box-orient: vertical; -webkit-line-clamp: 2;
}
.err.fixed { height: 43px; overflow: hidden; line-height: 1.5; }
.err { color: var(--stop); font-size: 12px; margin-top: 4px; }
.warn { color: var(--warn); font-size: 12px; margin-top: 4px; }
.cancel {
  width: 100%; margin-top: 10px; border: 0; border-radius: 10px; padding: 12px; font-size: 15px; font-weight: 600;
  color: #fff; background: var(--warn); cursor: pointer;
}
.meta { font-size: 12px; margin-top: 6px; line-height: 1.5; min-height: 6em; }
.err-inline { color: var(--stop); }
.extra { margin-top: 10px; padding-top: 10px; border-top: 1px solid var(--line); }
</style>

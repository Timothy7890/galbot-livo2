<script setup>
import { onMounted, onUnmounted, ref, computed, watch } from 'vue'
import { estop, exploreAction, getExplore, getStatus, releaseEstop, startRecording, stopRecording } from './api.js'
import RecordPanel from './components/RecordPanel.vue'
import LiveMap from './components/LiveMap.vue'
import SessionList from './components/SessionList.vue'
import CameraView from './components/CameraView.vue'
import ExplorePanel from './components/ExplorePanel.vue'
import FencePanel from './components/FencePanel.vue'

const status = ref({ status: 'connecting', sessions: [] })
const pending = ref('')       // 本地操作进行中的提示
const actionError = ref('')
const startFail = ref(null)   // 启动失败时停在哪一步，录制面板标出来；下次操作时清掉
let lastStart = null          // 启动中最后一次看到的进度
let timer = null
let exploreTimer = null

const recording = computed(() => status.value.status === 'recording')
const explore = ref(null)     // 录制中 explorer.py 的状态（自主建图）
// 探索策略：记住上次的选择（只是本浏览器的偏好，读写失败就用默认）
const strategy = ref((() => { try { return localStorage.getItem('exploreStrategy') || 'region' } catch { return 'region' } })())
watch(strategy, v => { try { localStorage.setItem('exploreStrategy', v) } catch { /* 无痕模式等 */ } })

async function refresh() {
  try {
    status.value = await getStatus()
    if (status.value.status === 'starting') {
      lastStart = { step: status.value.step || '', elapsed: Number(status.value.elapsed_s ?? 0),
                    stepElapsed: Number(status.value.step_elapsed_s ?? 0) }
    }
  } catch {
    status.value = { ...status.value, status: 'offline' }
  }
}

// 启动中 0.5 s 刷新一次（显示进度），平时 2 s
function schedule() {
  const fast = pending.value === 'starting' || status.value.status === 'starting'
  timer = setTimeout(async () => { await refresh(); schedule() }, fast ? 500 : 2000)
}

// 自主建图状态单独每秒刷新一次（录制状态 2 s 一次即可）
async function refreshExplore() {
  if (!recording.value) { explore.value = null; return }
  try { explore.value = await getExplore() } catch { /* 刚开始录制，程序还没就绪 */ }
}

async function onToggleExplore() {
  const enabled = explore.value?.enabled
  if (!enabled && !confirm('进入自主建图：机器人会自己移动，走遍场地后回到录制起点；' +
    '之后 2 分钟内没人取消就自动停止录制。\n\n' +
    '· 请确认周围没有人和易碎物品，场地出口已关闭\n' +
    '· 随时可点「退出自主建图」，或按本页 / 7011 遥控页的急停（暂停）/ 按方向键（人工接管，自动退出）\n\n进入？')) return
  actionError.value = ''
  try {
    const r = await exploreAction(enabled ? 'disable' : 'enable', enabled ? null : { strategy: strategy.value })
    if (!r.ok) actionError.value = r.msg
  } catch (e) {
    actionError.value = String(e)
  }
  refreshExplore()
}

// 禁行线：录制中在实时地图上画，explorer 规划时当墙（圈定自主建图的范围）
const fenceMode = ref(false)
const fenceMsg = ref('')
async function fenceAct(op, body) {
  const r = await exploreAction(op, body).catch(e => ({ ok: false, msg: String(e) }))
  fenceMsg.value = r.ok ? '' : (r.msg || '操作失败')
  refreshExplore()
}
watch(recording, r => { if (!r) fenceMode.value = false })

async function onCancelStop() {
  const r = await exploreAction('cancel')
  if (!r.ok) actionError.value = r.msg
  refreshExplore()
}

// 急停不确认、立即发；解除需确认
const estopError = ref('')
async function onEstop() {
  estopError.value = ''
  status.value = { ...status.value, estop: true }
  try {
    const r = await estop()
    if (!r.ok) estopError.value = r.msg || '急停失败'
  } catch (e) {
    estopError.value = `急停请求失败：${e}`
  }
  refresh()
}
async function onReleaseEstop() {
  if (!confirm('解除急停？\n\n解除后自主建图会继续移动底盘。')) return
  estopError.value = ''
  try {
    const r = await releaseEstop()
    if (!r.ok) estopError.value = r.msg || '解除失败'
  } catch (e) {
    estopError.value = String(e)
  }
  refresh()
}
function onKeyDown(e) {
  if (e.key === ' ' && e.target.tagName !== 'INPUT') { e.preventDefault(); onEstop() }
  if (e.key === 'Escape') fenceMode.value = false
}

async function onStart() {
  pending.value = 'starting'
  actionError.value = ''
  startFail.value = null
  lastStart = null
  explore.value = null
  try {
    const r = await startRecording()
    if (!r.ok) {
      actionError.value = r.msg
      // record.sh 的输出最后一行是"启动失败: 原因（日志见 ...）"
      const line = String(r.msg || '').split('\n').reverse().find(l => l.includes('启动失败')) || String(r.msg || '').split('\n').pop()
      startFail.value = { ...(lastStart || { step: '', elapsed: 0, stepElapsed: 0 }),
                          msg: line.replace(/^\[[\d:]+\]\s*/, '').replace(/^启动失败[:：]\s*/, '') }
    }
  } catch (e) {
    actionError.value = String(e)
  }
  pending.value = ''
  refresh()
}

async function onStop() {
  if (!confirm('停止录制并保存？')) return
  startFail.value = null
  pending.value = 'stopping'
  actionError.value = ''
  try {
    const r = await stopRecording()
    if (!r.ok) actionError.value = r.msg
  } catch (e) {
    actionError.value = String(e)
  }
  pending.value = ''
  refresh()
}

onMounted(() => {
  refresh()
  schedule()
  exploreTimer = setInterval(refreshExplore, 1000)
  window.addEventListener('keydown', onKeyDown)
})
onUnmounted(() => {
  clearTimeout(timer); clearInterval(exploreTimer)
  window.removeEventListener('keydown', onKeyDown)
})
</script>

<template>
  <main class="layout">
    <header>
      <h1>Galbot G1 建图录制</h1>
      <a class="navlink" href="nav.html">导航 →</a>
      <span class="muted">Mid-360 + 环视 / 头部相机原始数据 · FAST-LIVO2 实时建图 · 空格急停</span>
      <div v-if="status.stale?.length" class="stale">
        服务端代码已更新但没有重启（{{ status.stale.join('、') }}），页面功能可能失败。在机器人上运行 <code>web/web.sh restart</code>
      </div>
    </header>

    <!-- 左栏单独滚动：卡片内容（避障提示等）变高变矮不影响右侧地图的大小 -->
    <aside class="side">
    <section class="estop-box">
      <button v-if="!status.estop" class="estop" @click="onEstop">急停</button>
      <button v-else class="release" @click="onReleaseEstop">急停中 · 点击解除</button>
      <div v-if="status.estop === null && status.status !== 'connecting'" class="estop-msg">
        7011 遥控服务未就绪，急停可能无效
      </div>
      <div v-if="estopError" class="estop-msg">{{ estopError }}</div>
    </section>

    <RecordPanel
      class="panel"
      :status="status"
      :pending="pending"
      :action-error="actionError"
      :start-fail="startFail"
      @start="onStart"
      :explore="explore"
      v-model:strategy="strategy"
      @toggle-explore="onToggleExplore"
      @stop="onStop"
    />
    <ExplorePanel v-if="recording" class="exp" :explore="explore" @cancel-stop="onCancelStop">
      <FencePanel :fences="explore?.fences || []" :drawing="fenceMode" :disabled="!explore"
                  hint="在实时地图上画线当墙：自主建图不会越过，线另一侧不去采。生成导航地图时会带过去；人工遥控不受限。"
                  @toggle="fenceMode = !fenceMode" @remove="id => fenceAct('fence/delete', { id })"
                  @clear="fenceAct('fence/clear', {})" />
      <div v-if="fenceMsg" class="estop-msg">{{ fenceMsg }}</div>
    </ExplorePanel>
    <CameraView class="cam" :active="recording" :main-camera="status.main_camera" />
    <SessionList class="list" :sessions="status.sessions || []" :data-root="status.data_root" />
    </aside>
    <section class="map">
      <LiveMap :recording="recording" :explore="recording ? explore : null" :fence-mode="fenceMode"
               @fence="seg => fenceAct('fence', seg)" />
    </section>
  </main>
</template>

<style scoped>
.layout {
  display: grid;
  grid-template-columns: 340px 1fr;
  grid-template-rows: auto minmax(0, 1fr);
  grid-template-areas: "head head" "side map";
  gap: 16px;
  padding: 16px;
  height: 100vh;
  overflow: hidden;
}
.side {
  grid-area: side; min-height: 0; overflow-y: auto; overscroll-behavior: contain;
  display: flex; flex-direction: column; gap: 16px;
  scrollbar-gutter: stable;   /* 出现滚动条时左栏宽度不变 */
}
header { grid-area: head; display: flex; align-items: baseline; gap: 12px; flex-wrap: wrap; }
h1 { font-size: 20px; margin: 0; }
.navlink { color: #3b82f6; font-weight: 600; }
.stale { flex-basis: 100%; background: var(--stop); color: #fff; border-radius: 8px; padding: 8px 12px; font-size: 13px; }
.panel { grid-area: panel; }
.cam { grid-area: cam; }
.exp { grid-area: exp; }
.list { grid-area: list; flex-shrink: 0; }
.panel, .exp, .cam, .estop-box { flex-shrink: 0; }
.map { grid-area: map; min-height: 0; }
.estop-box { grid-area: estop; display: flex; flex-direction: column; gap: 6px; }
.estop, .release {
  border: 0; border-radius: 12px; padding: 14px; font-size: 20px; font-weight: 700; color: #fff; cursor: pointer;
}
.estop { background: var(--stop); }
.release { background: var(--warn); }
.estop-msg { color: var(--stop); font-size: 12px; }

/* 手机：急停 → 录制按钮 → 实时地图 → 相机 → 历史记录；急停固定在顶部 */
@media (max-width: 860px) {
  .estop-box { position: sticky; top: 0; z-index: 10; background: var(--bg); padding: 4px 0; }
  .layout {
    grid-template-columns: 1fr;
    grid-template-rows: auto auto auto auto 70vh auto auto;
    grid-template-areas: "head" "estop" "panel" "exp" "map" "cam" "list";
    height: auto;
    overflow: visible;
  }
  .side { display: contents; }
}
</style>

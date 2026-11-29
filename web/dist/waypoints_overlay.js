(() => {
  const root = document.createElement('aside')
  root.id = 'waypoint-overlay'
  root.innerHTML = `
    <style>
      #waypoint-overlay{position:fixed;right:14px;bottom:14px;z-index:9999;width:330px;max-height:58vh;overflow:auto;background:rgba(20,25,35,.96);color:#eee;border:1px solid #526071;border-radius:10px;padding:12px;font:13px system-ui,sans-serif;box-shadow:0 4px 18px #0008}
      #waypoint-overlay h3{margin:0 0 8px;font-size:15px} #waypoint-overlay .row{display:flex;gap:6px;margin:5px 0}
      #waypoint-overlay input,#waypoint-overlay select{min-width:0;flex:1;padding:6px;border:1px solid #536273;border-radius:6px;background:#202938;color:#eee}
      #waypoint-overlay button{padding:6px 8px;border:1px solid #66768a;border-radius:6px;background:#2c3a4d;color:#eee;cursor:pointer}
      #waypoint-overlay button:hover{background:#3b5068} #waypoint-overlay .muted{color:#aab5c3;font-size:12px}
      #waypoint-overlay .wp{display:flex;align-items:center;justify-content:space-between;gap:5px;border-top:1px solid #394657;padding:6px 0}
      #waypoint-overlay .wp small{color:#aab5c3} #waypoint-overlay .msg{margin-top:6px;color:#8dd5a8;white-space:pre-wrap}
    </style>
    <h3>命名导航点</h3>
    <div class="muted">按当前地图保存；“规划”只规划路线，不会直接出发。</div>
    <div class="row"><select id="wp-session"></select></div>
    <div class="row"><input id="wp-name" placeholder="名称，例如：充电桩" maxlength="64"></div>
    <div class="row"><input id="wp-x" type="number" step="0.001" placeholder="x（米）"><input id="wp-y" type="number" step="0.001" placeholder="y（米）"></div>
    <div class="row"><input id="wp-yaw" type="number" step="0.001" placeholder="yaw（弧度，可空）"><button id="wp-fill">填入待确认目标</button></div>
    <div class="row"><button id="wp-current">读取当前位置 / 朝向</button></div>
    <div class="row"><button id="wp-save">保存 / 更新</button><button id="wp-refresh">刷新</button></div>
    <div id="wp-list"></div><div id="wp-msg" class="msg"></div>`
  document.body.appendChild(root)
  const $ = id => document.getElementById(id), msg = t => { $('wp-msg').textContent = t || '' }
  let maps = [], current = '', pendingTarget = null, currentPose = null
  const api = (path, opt) => fetch(path, opt).then(async r => { const d = await r.json().catch(() => ({})); if (!r.ok) throw Error(d.msg || d.error || ('HTTP ' + r.status)); return d })
  const body = () => { const name=$('wp-name').value.trim(), x=Number($('wp-x').value), y=Number($('wp-y').value), ys=$('wp-yaw').value.trim(); if(!name||!Number.isFinite(x)||!Number.isFinite(y)) throw Error('请填写名称、x、y'); const d={session:current,name,x,y}; if(ys) { const yaw=Number(ys); if(!Number.isFinite(yaw)) throw Error('yaw 无效'); d.yaw=yaw } return d }
  async function loadMaps(){ const d=await api('/api/nav'); if(Array.isArray(d.pose)&&d.pose.length>=3) currentPose=d.pose; maps=d.maps||[]; const running=(d.map||'').match(/\/(\d{8}_\d{6})\/nav$/); if(running) current=running[1]; if(!current && maps[0]) current=maps[0].session; $('wp-session').innerHTML=maps.map(m=>'<option value="'+m.session+'">'+(m.name||m.session)+'（'+m.session+'）</option>').join(''); $('wp-session').value=current; await list() }
  async function list(){ current=$('wp-session').value; if(!current){$('wp-list').innerHTML='';return} const arr=await api('/api/nav/waypoints?session='+encodeURIComponent(current)); $('wp-list').innerHTML=arr.length?arr.map(w=>'<div class="wp"><span><b>'+w.name+'</b><br><small>('+Number(w.x).toFixed(3)+', '+Number(w.y).toFixed(3)+')'+(w.yaw==null?'':' · yaw '+Number(w.yaw).toFixed(3))+'</small></span><span><button data-use="'+encodeURIComponent(JSON.stringify(w))+'">规划</button> <button data-del="'+encodeURIComponent(w.name)+'">删除</button></span></div>').join(''):'<div class="muted">还没有保存的导航点。</div>' }
  async function pollPose(){ try { const d=await api('/api/nav'); if(Array.isArray(d.pose)&&d.pose.length>=3) currentPose=d.pose; else { const p=await api('/api/nav/pose'); if(Array.isArray(p.pose)&&p.pose.length>=3) currentPose=p.pose } } catch {} }
  setInterval(pollPose, 1000); pollPose();
  $('wp-session').onchange=list; $('wp-refresh').onclick=()=>list().catch(e=>msg(e.message)); $('wp-fill').onclick=()=>{if(pendingTarget){$('wp-x').value=pendingTarget[0];$('wp-y').value=pendingTarget[1];$('wp-yaw').value=pendingTarget.length>2?pendingTarget[2]:'';msg('已填入当前待确认目标')}else msg('当前没有待确认路线')}; $('wp-current').onclick=async()=>{await pollPose(); if(currentPose&&currentPose.length>=3){$('wp-x').value=currentPose[0];$('wp-y').value=currentPose[1];$('wp-yaw').value=currentPose[2];msg('已填入机器人当前位置和朝向')}else msg('暂时没有可用的机器人当前位置，请确认导航服务正在运行')}
  $('wp-save').onclick=async()=>{try{const d=body();const r=await api('/api/nav/waypoints',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(d)});msg(r.msg);await list()}catch(e){msg(e.message)}}
  $('wp-list').onclick=async e=>{const u=e.target.dataset.use,d=e.target.dataset.del; try{if(u){const w=JSON.parse(decodeURIComponent(u)); await api('/api/nav/plan',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({x:w.x,y:w.y,...(w.yaw==null?{}:{yaw:w.yaw})})});msg('已规划该导航点，请在原导航页面确认出发')}else if(d&&confirm('删除导航点“'+decodeURIComponent(d)+'”？')){const r=await api('/api/nav/waypoints/delete',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({session:current,name:decodeURIComponent(d)})});msg(r.msg);await list()}}catch(err){msg(err.message)}}
  try{const es=new EventSource('/api/nav/stream');es.addEventListener('state',e=>{try{const s=JSON.parse(e.data);if(s.pending&&s.pending.target){pendingTarget=s.pending.target} if(Array.isArray(s.pose)&&s.pose.length>=3){currentPose=s.pose}}catch{}})}catch{}
  loadMaps().catch(e=>msg(e.message))
})()

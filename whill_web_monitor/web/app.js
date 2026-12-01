'use strict';
const $ = (id) => document.getElementById(id);
const canvas = $('map-canvas');
const wrap = $('map-wrap');
const ctx = canvas.getContext('2d', {alpha: false});
const mapImage = new Image();
let map = null, route = [], state = null, connectedAt = 0;
let view = {scale: 1, x: 0, y: 0, follow: true};
let renderPending = false, fitNeeded = true, costmapCanvas = null, costmapKey = null;
const pointers = new Map();
let gesture = null;
const trace = [];

function worldToPixel(x, y) {
  const dx = x - map.origin[0], dy = y - map.origin[1], a = map.origin[2];
  return {x: (dx * Math.cos(a) + dy * Math.sin(a)) / map.resolution,
          y: map.height - (-dx * Math.sin(a) + dy * Math.cos(a)) / map.resolution};
}
function scheduleRender() {
  if (renderPending) return;
  renderPending = true;
  requestAnimationFrame(() => {renderPending = false; render();});
}
function screenSize() {const r = wrap.getBoundingClientRect(); return {w: r.width, h: r.height};}
function fitView() {
  if (!map) return;
  const {w, h} = screenSize();
  view.scale = Math.min((w - 24) / map.width, (h - 24) / map.height);
  view.x = (w - map.width * view.scale) / 2;
  view.y = (h - map.height * view.scale) / 2;
  fitNeeded = false;
  scheduleRender();
}
function followPose() {
  if (!map || !state?.pose || !view.follow) return;
  const {w, h} = screenSize(), p = worldToPixel(state.pose.x, state.pose.y);
  view.x = w / 2 - p.x * view.scale;
  view.y = h / 2 - p.y * view.scale;
}
function zoomAt(factor, x, y) {
  const target = Math.max(0.02, Math.min(50, view.scale * factor));
  const ratio = target / view.scale;
  view.x = x - (x - view.x) * ratio;
  view.y = y - (y - view.y) * ratio;
  view.scale = target;
  view.follow = false;
  updateFollowButton();
  scheduleRender();
}
function drawPolyline(points, style, width, dashed = false) {
  if (!points || points.length < 2) return;
  ctx.beginPath();
  points.forEach((item, i) => {const p = worldToPixel(item[0], item[1]); if (i === 0) ctx.moveTo(p.x,p.y); else ctx.lineTo(p.x,p.y);});
  ctx.strokeStyle = style;
  ctx.lineWidth = width / view.scale;
  ctx.setLineDash(dashed ? [9 / view.scale, 6 / view.scale] : []);
  ctx.stroke();
  ctx.setLineDash([]);
}
function prepareCostmap(data) {
  if (!data || data.frame_id !== 'map' || typeof data.data_b64 !== 'string') return null;
  if (costmapKey === data.data_b64 && costmapCanvas) return costmapCanvas;
  let raw;
  try {raw = atob(data.data_b64);} catch {return null;}
  if (raw.length !== data.width * data.height) return null;
  const off = document.createElement('canvas');
  off.width = data.width; off.height = data.height;
  const c = off.getContext('2d');
  const pixels = c.createImageData(off.width, off.height);
  for (let row = 0; row < data.height; row++) {
    for (let col = 0; col < data.width; col++) {
      const v = raw.charCodeAt((data.height - row - 1) * data.width + col);
      const i = (row * data.width + col) * 4;
      if (v === 255 || v < 30) continue;
      const lethal = v >= 80;
      pixels.data[i] = lethal ? 214 : 240;
      pixels.data[i + 1] = lethal ? 58 : 159;
      pixels.data[i + 2] = lethal ? 65 : 41;
      pixels.data[i + 3] = lethal ? 185 : 125;
    }
  }
  c.putImageData(pixels, 0, 0);
  costmapCanvas = off;
  costmapKey = data.data_b64;
  return off;
}
function drawCostmap(data) {
  const grid = prepareCostmap(data);
  if (!grid) return;
  const [ox,oy,yaw] = data.origin, w = data.width * data.resolution, h = data.height * data.resolution;
  const rotate = (x,y) => ({x: ox + x*Math.cos(yaw) - y*Math.sin(yaw), y: oy + x*Math.sin(yaw) + y*Math.cos(yaw)});
  const tlw = rotate(0,h), trw = rotate(w,h), blw = rotate(0,0);
  const tl = worldToPixel(tlw.x,tlw.y), tr = worldToPixel(trw.x,trw.y), bl = worldToPixel(blw.x,blw.y);
  ctx.save();
  ctx.transform((tr.x-tl.x)/data.width,(tr.y-tl.y)/data.width,
                (bl.x-tl.x)/data.height,(bl.y-tl.y)/data.height,tl.x,tl.y);
  ctx.drawImage(grid,0,0);
  ctx.restore();
}
function render() {
  if (!map || !mapImage.complete || !mapImage.naturalWidth) return;
  const {w,h} = screenSize();
  if (fitNeeded) fitView();
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const cw = Math.ceil(w*dpr), ch = Math.ceil(h*dpr);
  if (canvas.width !== cw || canvas.height !== ch) {canvas.width=cw; canvas.height=ch;}
  ctx.setTransform(dpr,0,0,dpr,0,0);
  ctx.fillStyle = '#dce3e8'; ctx.fillRect(0,0,w,h);
  ctx.translate(view.x,view.y); ctx.scale(view.scale,view.scale);
  ctx.drawImage(mapImage,0,0);
  if (state?.costmap) drawCostmap(state.costmap);
  if (route.length > 1) {
    drawPolyline(route.map(p=>[p.x,p.y]),'#3b82bb',2.5,true);
    let limit = null;
    for (let i=0;i<route.length-1;i++) {
      if (Number.isFinite(route[i].speed_limit_mps)) limit = route[i].speed_limit_mps;
      if (limit !== null) drawPolyline([[route[i].x,route[i].y],[route[i+1].x,route[i+1].y]],'#be8a28',3.5,true);
    }
  }
  if (state?.plan?.length) drawPolyline(state.plan,'#246ed0',3.2,false);
  if (state?.saved_global_route?.length) drawPolyline(state.saved_global_route,'#7558b5',3,false);
  if (state?.saved_global_segment?.length) drawPolyline(state.saved_global_segment,'#d07824',4,false);
  drawPolyline(trace,'#18a477',2.5,false);
  const current = state?.mission?.current;
  for (const wp of route) {
    const p = worldToPixel(wp.x,wp.y), active = wp.id === current;
    const wait = wp.wait_time_sec > 0, speed = Number.isFinite(wp.speed_limit_mps);
    const r = (active ? 7 : wait || speed ? 5.5 : 3.4)/view.scale;
    ctx.beginPath();
    if (wait) ctx.rect(p.x-r,p.y-r,2*r,2*r);
    else if (speed) {ctx.moveTo(p.x,p.y-r);ctx.lineTo(p.x+r,p.y);ctx.lineTo(p.x,p.y+r);ctx.lineTo(p.x-r,p.y);ctx.closePath();}
    else ctx.arc(p.x,p.y,r,0,2*Math.PI);
    ctx.fillStyle = wait ? '#d15149' : speed ? '#d49b33' : active ? '#ed9b3a' : '#fff';ctx.fill();
    ctx.strokeStyle = active ? '#202e38' : !wp.skippable ? '#202e38' : '#237cb8'; ctx.lineWidth = (active ? 3 : 1.8)/view.scale;ctx.stroke();
    if (wait && speed) {ctx.fillStyle='#d49b33';ctx.fillRect(p.x,p.y-r,r,2*r);}
    if (active || wait || speed) {
      const detail = `${wait ? ` ${wp.wait_time_sec}s` : ''}${speed ? ` ${wp.speed_limit_mps}m/s` : ''}`;
      ctx.font = `${12/view.scale}px sans-serif`;ctx.fillStyle='#1b2c3a';ctx.fillText(wp.id+detail,p.x+9/view.scale,p.y-10/view.scale);
    }
  }
  if (state?.pose) {
    const p = worldToPixel(state.pose.x,state.pose.y);
    ctx.save();ctx.translate(p.x,p.y);ctx.rotate(map.origin[2]-state.pose.yaw);
    ctx.beginPath();ctx.arc(0,0,18/view.scale,0,2*Math.PI);ctx.fillStyle='#2f8dca22';ctx.fill();
    ctx.beginPath();ctx.moveTo(16/view.scale,0);ctx.lineTo(-10/view.scale,-9/view.scale);ctx.lineTo(-6/view.scale,0);ctx.lineTo(-10/view.scale,9/view.scale);ctx.closePath();
    ctx.fillStyle='#1678bd';ctx.strokeStyle='#fff';ctx.lineWidth=2/view.scale;ctx.fill();ctx.stroke();ctx.restore();
  }
  const metersPer100px = 100 * map.resolution / view.scale;
  $('map-scale').textContent = `100px ≈ ${metersPer100px.toFixed(metersPer100px < 1 ? 2 : 1)}m`;
}
function updateFollowButton() {
  $('follow').textContent = view.follow ? '追従 ON' : '追従 OFF';
  $('follow').classList.toggle('selected',view.follow);
}
function setValue(id,text,cls='') {const el=$(id);el.textContent=text;el.className=cls;}
function labelState(value) {
  if (typeof value === 'object' && value !== null) value = value.state;
  const labels = {ok:'正常',active:'稼働中',error:'異常',lost:'途絶',warning:'警告',waiting:'待機中',unknown:'未取得'};
  return labels[value] || '未取得';
}
function classState(value) {
  if (typeof value === 'object' && value !== null) value = value.state;
  return ['ok','active'].includes(value) ? 'ok' : ['error','lost'].includes(value) ? 'error' : value === 'warning' ? 'warning' : 'unknown';
}
function performanceNumber(value, digits = 1) {
  return Number.isFinite(value) ? value.toFixed(digits) : '—';
}
function performanceRows(id, rows, columns = 4) {
  const body = $(id);
  body.replaceChildren();
  for (const values of rows) {
    const row = document.createElement('tr');
    values.forEach((value, index) => {
      const cell = document.createElement(index === 0 ? 'th' : 'td');
      if (index === 0) cell.scope = 'row';
      cell.textContent = value;
      row.appendChild(cell);
    });
    body.appendChild(row);
  }
  if (!rows.length) {
    const row = document.createElement('tr'), cell = document.createElement('td');
    cell.colSpan = columns;
    cell.textContent = '未取得または更新停止';
    row.appendChild(cell);
    body.appendChild(row);
  }
}
function showTopicPerformance(perf) {
  const all = Object.entries(perf?.topics || {});
  const select = $('topic-filter');
  const selected = select.value;
  const groups = [...new Set(all.map(([,row])=>row.group || 'Other'))];
  if ([...select.options].map(o=>o.value).join('|') !== ['all',...groups].join('|')) {
    select.replaceChildren();
    for (const group of ['all',...groups]) {
      const option = document.createElement('option');
      option.value=group;option.textContent=group==='all'?'すべて':group;select.appendChild(option);
    }
    select.value=groups.includes(selected)?selected:'all';
  }
  const labels = {ok:'正常',waiting:'待機/計測中',missing:'未受信',lost:'更新停止',warning:'低頻度/遅延',inactive:'対象外',disabled:'購読無効',event:'イベント型',conditional:'経路状態未確認',unavailable:'集約情報なし'};
  const issues = new Set(['warning','lost','missing','waiting','unavailable']);
  const rows = all.filter(([,row])=>(select.value==='all'||(row.group||'Other')===select.value)&&(!$('topic-issues').checked||issues.has(row.state)));
  const count = all.filter(([,row])=>issues.has(row.state)).length;
  $('topic-summary').textContent=perf?`${all.length}項目 / 要確認 ${count}`:'未取得・更新停止';
  performanceRows('performance-topics', rows.map(([name,row])=>[
    row.topic||name, labels[row.state]||'判定なし', performanceNumber(row.rate_hz,2), performanceNumber(row.expected_hz,2),
    performanceNumber(row.max_gap_ms),performanceNumber(row.age_ms),performanceNumber(row.delay_ms),performanceNumber(row.max_delay_ms),performanceNumber(row.stamp_age_ms)
  ]),9);
  const tbody=$('performance-topics');
  rows.forEach(([,row],i)=>{const cell=tbody.rows[i]?.cells[1];if(cell)cell.className=row.state==='ok'?'ok':['lost','missing'].includes(row.state)?'error':issues.has(row.state)?'warning':'unknown';});
}

function showPerformance(data) {
  const perf = data.performance, system = perf?.system;
  const status = perf ? 'ok' : data.performance_status === 'lost' ? 'lost' : 'waiting';
  setValue('performance-status', {ok:'受信中',lost:'更新停止',waiting:'未取得'}[status], `chip ${classState(status)}`);
  $('performance-cpu').textContent = `${performanceNumber(system?.cpu_pct)} %`;
  $('performance-core').textContent = `${performanceNumber(system?.max_core_pct)} %`;
  $('performance-memory').textContent = `${performanceNumber(system?.memory_pct)} %`;
  $('performance-memory-used').textContent = `${performanceNumber(system?.memory_used_gib, 2)} GiB`;
  showTopicPerformance(perf);
  performanceRows('performance-processes', Object.entries(perf?.processes || {}).map(([name, proc]) =>
    [name, performanceNumber(proc.count, 0), performanceNumber(proc.cpu_pct), performanceNumber(proc.rss_mib)]));
}
function showDiagnostics(data) {
  const safety = data.safety?.find(row => row.values?.safety_state !== undefined);
  const value = safety?.values?.safety_state;
  const labels = {normal:'NORMAL',degraded:'DEGRADED',unsafe:'UNSAFE'};
  setValue('navigation-safety', labels[value] || '未取得', value==='normal'?'ok':value==='degraded'?'warning':value==='unsafe'?'error':'unknown');
  $('navigation-safety-detail').textContent = safety ? [safety.message, safety.values?.warnings].filter(Boolean).join(' / ') : '未取得または更新停止';
  const rows = Array.isArray(data.health) ? data.health : [];
  const levelLabels = {0:'OK',1:'WARN',2:'ERROR',3:'STALE'};
  const levelClasses = {0:'ok',1:'warning',2:'error',3:'unknown'};
  const target = $('health-rows');
  const expanded = new Set([...target.querySelectorAll('details[open]')].map(el=>el.dataset.name));
  target.replaceChildren();
  if (!rows.length) {const p=document.createElement('p');p.textContent='未取得または更新停止';target.appendChild(p);}
  for (const row of rows) {
    const item=document.createElement('details'), head=document.createElement('summary'), detail=document.createElement('p');
    item.dataset.name=row.name; item.open=expanded.has(row.name);
    head.textContent=`${levelLabels[row.level] ?? row.level} | ${row.name}`;
    head.className=levelClasses[row.level] || 'unknown';
    detail.textContent=[row.message,...Object.entries(row.values || {}).map(([k,v])=>`${k}: ${v}`)].join('\n');
    detail.style.whiteSpace='pre-wrap';detail.style.overflowWrap='anywhere';
    item.append(head,detail);target.appendChild(item);
  }
}
function showState(data) {
  showDiagnostics(data);
  showPerformance(data);
  const whill = data.whill || {state:'unknown'};
  setValue('whill',labelState(whill),classState(whill));
  $('whill-detail').textContent = `電源：${whill.power_on===true?'ON':whill.power_on===false?'OFF':'未取得'} ／ エラーコード：${Number.isInteger(whill.error)?whill.error:'未取得'}`;
  setValue('localization',labelState(data.localization),classState(data.localization));
  setValue('nav2',labelState(data.nav2),classState(data.nav2));
  const ready = data.system_ready;
  setValue('ready-state',ready === true ? 'システム準備完了' : ready === false ? '準備未完了' : '総合状態不明', `chip ${ready===true?'ok':ready===false?'warning':'unknown'}`);
  const speed = data.velocity?.linear_mps;
  $('speed').textContent = Number.isFinite(speed) ? `${speed.toFixed(2)} m/s` : '— m/s';
  for (const key of ['ouster','urg_front','urg_left','urg_right','ouster_obstacles','ouster_clearing','odom']) {
    const value = data.sensors?.[key] || 'unknown';setValue(key,labelState(value),classState(value));
  }
  const m = data.mission || {};
  const phaseLabels = {idle:'待機中',preflight:'事前確認',planning:'経路計画',running:'走行中（推定）',navigating:'走行処理中',retrying:'再試行',aligning:'姿勢合わせ',stopping:'停止確認中', safe_hold: '安全停止中', at_waypoint:'到達・処理中',waiting:'一時停止中',applying_speed:'速度設定中',finalizing:'終了処理',completed:'完了',aborted:'中止',safety_warning:'要確認',unknown:'状態不明'};
  const known = [m.total,m.reached,m.skipped].every(Number.isInteger);
  const done = known ? m.reached + m.skipped : null, total = known ? m.total : null;
  const progress = known && total > 0 ? Math.round(100*done/total) : 0;
  const phase = m.phase || 'unknown';
  setValue('mission-phase',phaseLabels[phase] || '不明',`chip ${phase==='completed'?'ok':phase==='aborted'||phase==='safety_warning'?'error':['running','navigating','waiting','planning','preflight','retrying','aligning','stopping','safe_hold','at_waypoint','applying_speed','finalizing'].includes(phase)?'warning':'unknown'}`);
  $('mission-fraction').textContent = known ? `${done} / ${total}` : '— / —';
  $('mission-percent').textContent = known ? `${progress}%` : '—';
  $('mission-progress').style.width = `${progress}%`;
  const sourceLabels = {live:'経路状態：周期受信中',event_only:'経路状態：イベントのみ（参考・鮮度保証なし）',lost:'経路状態：更新停止',last_terminal:'経路状態：最後に受信した終了状態',unavailable:'経路状態：未取得'};
  $('mission-source').textContent = (sourceLabels[m.source] || '経路状態：未取得') + (m.route_match === false ? ' ／ 表示用Waypointファイル不一致' : '');
  $('last-waypoint-event').textContent = data.waypoint_event ? `受信イベント：${data.waypoint_event.event} ${data.waypoint_event.waypoint_id || ''}` : '受信イベント：未取得';
  $('mission-current').textContent = m.current ? `${m.source==='event_only'?'現在/次の点（推定）':'現在の処理対象'}：${m.current}` : phase==='completed' ? '経路走行が完了しました' : phase==='idle' ? '走行開始を待機しています' : '現在の目標は未取得です';
  $('mission-next').textContent = `次の登録点（スキップ前）：${m.next || '—'}`;
  const wp = m.route_match === true ? route.find(p=>p.id===m.current) : null;
  $('mission-description').textContent = wp?.description || '';
  $('mission-wait').textContent = phase==='waiting' ? `一時停止残り：${Number.isFinite(m.wait_remaining_sec) ? m.wait_remaining_sec.toFixed(1)+' 秒' : '未取得'}${Number.isFinite(m.wait_time_sec) ? ` ／ 設定 ${m.wait_time_sec} 秒` : ''}` : '停止残り時間：—';
  const limit = data.speed_limit, wd = data.velocity_command;
  $('route-speed').textContent = !limit ? '未取得' : limit.value === 0 ? '制限解除' : `${limit.value.toFixed(2)} ${limit.percentage ? '%' : 'm/s'}`;
  $('velocity-command-speed').textContent = wd ? `${wd.forward_limit_mps.toFixed(2)} m/s` : '未取得';
  $('velocity-command-output').textContent = wd ? `${wd.output_linear_mps.toFixed(2)} m/s / ${wd.output_angular_rps.toFixed(2)} rad/s` : '未取得';
  $('velocity-command-hold').textContent = wd ? `${wd.route_hold?'要求あり':'要求なし'} / ${wd.inhibited?'抑止中':'抑止なし'}` : '未取得';
  $('velocity-command-detail').textContent = wd ? `速度指令管理：経路 ${wd.route_valid?'有効':'無効'} ／ 安全許可 ${wd.localization_valid?'有効':'無効'} ／ 指令 ${wd.command_valid?'有効':'無効'} ／ ラッチ ${wd.safety_latched===true?'保持':wd.safety_latched===false?'なし':'未取得'}` : '速度指令管理状態：未取得';
  $('mission-reason').hidden = !m.reason;
  if (m.reason) $('mission-reason').textContent = `理由：${m.reason}`;
  if (data.pose) {
    $('position').textContent = `位置 x=${data.pose.x.toFixed(2)}m  y=${data.pose.y.toFixed(2)}m  yaw=${(data.pose.yaw*180/Math.PI).toFixed(0)}°`;
    const last=trace[trace.length-1];
    if (!last || Math.hypot(last[0]-data.pose.x,last[1]-data.pose.y) > .05) {
      trace.push([data.pose.x,data.pose.y]);if(trace.length>1500) trace.shift();
    }
  } else $('position').textContent='位置：未取得または更新停止';
}
function updateConnection(ok) {
  $('connection-dot').className = `dot ${ok?'online':'offline'}`;
  $('connection-text').textContent = ok ? '接続中' : '通信断・状態不明';
}
async function loadStatic() {
  try {
    const [mapResp,routeResp] = await Promise.all([fetch('/api/map'),fetch('/api/route')]);
    if (!mapResp.ok || !routeResp.ok) throw new Error('地図または経路の取得に失敗');
    map = await mapResp.json();
    route = (await routeResp.json()).waypoints || [];
    mapImage.onload = () => {fitNeeded=true;$('map-overlay').hidden=true;scheduleRender();};
    mapImage.onerror = () => {$('map-overlay').textContent='地図画像を読み込めません';};
    mapImage.src=map.image;
  } catch(error) {$('map-overlay').textContent=error.message;}
}
$('zoom-in').addEventListener('click',()=>{const {w,h}=screenSize();zoomAt(1.4,w/2,h/2);});
$('zoom-out').addEventListener('click',()=>{const {w,h}=screenSize();zoomAt(1/1.4,w/2,h/2);});
$('fit').addEventListener('click',()=>{view.follow=false;updateFollowButton();fitView();});
$('follow').addEventListener('click',()=>{view.follow=!view.follow;updateFollowButton();followPose();scheduleRender();});
canvas.addEventListener('wheel',(event)=>{event.preventDefault();const r=canvas.getBoundingClientRect();zoomAt(event.deltaY<0?1.18:1/1.18,event.clientX-r.left,event.clientY-r.top);},{passive:false});
canvas.addEventListener('pointerdown',(event)=>{canvas.setPointerCapture(event.pointerId);pointers.set(event.pointerId,{x:event.clientX,y:event.clientY});gesture=null;});
canvas.addEventListener('pointermove',(event)=>{
  if(!pointers.has(event.pointerId))return;
  const before=pointers.get(event.pointerId), dx=event.clientX-before.x, dy=event.clientY-before.y;
  pointers.set(event.pointerId,{x:event.clientX,y:event.clientY});
  view.follow=false;updateFollowButton();
  if(pointers.size===1){view.x+=dx;view.y+=dy;gesture=null;}
  else if(pointers.size===2){
    const pts=[...pointers.values()],cx=(pts[0].x+pts[1].x)/2-canvas.getBoundingClientRect().left;
    const cy=(pts[0].y+pts[1].y)/2-canvas.getBoundingClientRect().top;
    const d=Math.hypot(pts[0].x-pts[1].x,pts[0].y-pts[1].y);
    if(gesture && gesture.d>1){view.x+=cx-gesture.cx;view.y+=cy-gesture.cy;zoomAt(d/gesture.d,cx,cy);}
    gesture={cx,cy,d};
  }
  scheduleRender();
});
for(const type of ['pointerup','pointercancel','lostpointercapture'])canvas.addEventListener(type,(event)=>{pointers.delete(event.pointerId);gesture=null;});
window.addEventListener('resize',()=>{fitNeeded=true;scheduleRender();});
$('topic-filter').addEventListener('change',()=>showTopicPerformance(state?.performance));
$('topic-issues').addEventListener('change',()=>showTopicPerformance(state?.performance));
loadStatic();
const source=new EventSource('/api/events');
source.onmessage=(event)=>{
  try {state=JSON.parse(event.data);connectedAt=Date.now();updateConnection(true);showState(state);followPose();scheduleRender();}
  catch(error){console.warn('Invalid monitoring event:',error);}
};
source.onerror=()=>{updateConnection(false);};
setInterval(()=>{
  const age=(Date.now()-connectedAt)/1000;
  if(!connectedAt||age>3.5) {
    updateConnection(false);
    // Suppress stale telemetry, not just the connection indicator.
    if(state){state={...state,pose:null,velocity:null,plan:[],costmap:null,system_ready:null,whill:{state:'unknown'},
      localization:{state:'unknown'},nav2:{state:'unknown'},sensors:{},performance:null,performance_status:'lost',
      velocity_command:null,health:null,safety:null,waypoint_event:null,saved_global_route:[],saved_global_segment:[],speed_limit:null,mission:{...state.mission,phase:'unknown',total:null,reached:null,skipped:null,current:null,next:null,reason:null,wait_remaining_sec:null,source:'lost'}};showState(state);scheduleRender();}
  }
  $('last-update').textContent = connectedAt ? `最終更新：${age.toFixed(1)}秒前` : '最終更新：なし';
},1000);

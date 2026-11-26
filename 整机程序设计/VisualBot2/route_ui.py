#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
route_ui.py —— 赛前标定台：在 RDK 桌面/浏览器上「选启停区 + 点障碍槽位 → 规划 → 跑图」
===============================================================================
这是赛前 30 秒要用到的那个界面：

    ┌──────────────────────────┬──────────────────────┐
    │                          │ ① 选出发区            │
    │     2400×2400 场地图      │   ○ 启停区1(右上)     │
    │                          │   ● 启停区2(右下)     │
    │   ● 障碍候选槽位(12个)     │                      │
    │   ✕ 已判有障碍             │ ② 点障碍（点2个）      │
    │   # 淡黄禁区              │   槽位 5  ✕          │
    │   ▭ 环区/转盘             │   槽位 9  ✕          │
    │   ─ 规划出的路线           │                      │
    │                          │ ③ [规划路线]          │
    │                          │ ④ [生成 route_gen.py]│
    │                          │ ⑤ [跑图]             │
    └──────────────────────────┴──────────────────────┘

--------------------------------------------------------------------------
★在 RDK 桌面上显示（重要）
--------------------------------------------------------------------------
    cd /root/VisualBot2
    export DISPLAY=:0 XAUTHORITY=/var/run/lightdm/root/:0
    python3 -u route_ui.py --open

    `--open` 会自动用 xdg-open 把浏览器打到 HDMI 屏上。
    如果已经手动开了浏览器，去掉 --open，直接访问 http://127.0.0.1:8096/

--------------------------------------------------------------------------
端口约定（别同时开占同一端口的）
--------------------------------------------------------------------------
    8092 monitor_ui      双路监控
    8093 cyl_stream_ui   黑柱检测 + 测距
    8094 test_avoid      HSV 避障兜底
    8095 calib_ui        下视相机标定
    8096 route_ui        ★本文件
===============================================================================
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import field2026 as F           # noqa: E402
import route_plan as RP         # noqa: E402

DEFAULT_PORT = 8096
GEN_PATH = os.path.join(HERE, "route_gen.py")

#: 界面状态
STATE = {
    "start": 1,
    "blocked": [],
    "heading": 0.0,
    "inflate": RP.INFLATE_MM,
    "plan": None,
    "err": None,
    "log": [],
}
LOCK = threading.Lock()


def log(msg):
    with LOCK:
        STATE["log"].append(str(msg))
        STATE["log"] = STATE["log"][-40:]
    print("[ui] %s" % msg, flush=True)


def refresh_plan():
    """按当前选择重新规划"""
    with LOCK:
        start = STATE["start"]
        blocks = sorted(set(int(b) for b in STATE["blocked"]))
        inflate = float(STATE["inflate"])
        heading = float(STATE.get("heading", 0.0))
    if len(blocks) > 2:
        with LOCK:
            STATE["err"] = "最多只能选 2 个障碍（现在 %d 个）" % len(blocks)
            STATE["plan"] = None
        return
    try:
        res = RP.plan(start, blocks, inflate=inflate, heading0=heading)
    except Exception as e:                                 # noqa: BLE001
        with LOCK:
            STATE["err"] = "规划异常: %r" % (e,)
            STATE["plan"] = None
        return
    if not res["ok"]:
        with LOCK:
            STATE["err"] = res["err"]
            STATE["plan"] = None
        log("规划失败: %s" % res["err"])
        return
    probs = RP.validate(res, blocks)
    stages = []
    for s in res["stages"]:
        stages.append(dict(name=s["name"], note=s["note"],
                           path=[[round(x, 1), round(y, 1)] for x, y in s["path"]],
                           dist=s["dist"]))
    total = sum(s["dist"] for s in res["stages"])
    with LOCK:
        STATE["plan"] = dict(stages=stages, actions=res["actions"],
                             total=round(total, 1), problems=probs)
        STATE["err"] = None
    log("规划成功: 启停区%d 障碍%s → %d 段 %.0fmm %d 动作%s"
        % (start, blocks, len(stages), total, len(res["actions"]),
           "" if not probs else "  ⚠ 有安全告警"))
    return res


# ===========================================================================
PAGE = r"""<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>赛前标定 · 2026智能搬运</title>
<style>
 :root{--bg:#11141a;--fg:#e8eaed;--mut:#8b94a3;--acc:#2ecc71;--bad:#e74c3c;--warn:#f39c12}
 *{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
 body{margin:0;background:var(--bg);color:var(--fg);
      font:15px/1.5 -apple-system,"Segoe UI","Microsoft YaHei",sans-serif}
 header{padding:9px 14px;background:#1a1f28;border-bottom:1px solid #2a3140;
        display:flex;gap:14px;align-items:center;flex-wrap:wrap}
 h1{font-size:16px;margin:0;font-weight:600}
 .tag{font-size:12px;color:var(--mut)}
 main{display:flex;gap:12px;padding:12px;flex-wrap:wrap}
 .left{flex:1 1 700px;min-width:320px}
 .right{flex:0 0 330px;min-width:300px}
 .card{background:#1a1f28;border:1px solid #2a3140;border-radius:10px;
       padding:11px;margin-bottom:11px}
 .card h2{font-size:13px;margin:0 0 8px;color:#c9d1d9;font-weight:600}
 canvas{display:block;width:100%;height:auto;background:#0d1015;
        border-radius:8px;touch-action:manipulation}
 button{background:#232a36;color:var(--fg);border:1px solid #333c4c;border-radius:9px;
        padding:12px;font-size:15px;min-height:48px;width:100%;cursor:pointer;margin:5px 0}
 button:hover{background:#2c3644}
 button.pri{background:#1f6feb;border-color:#2f81f7}
 button.ok{background:#1b6b3a;border-color:#2ecc71}
 button.bad{background:#6b2222;border-color:#a33}
 .kv{display:flex;justify-content:space-between;padding:4px 0;
     border-bottom:1px dashed #252c38;font-size:14px}
 .kv b{color:var(--acc)}
 .hint{font-size:12.5px;color:var(--mut);margin-top:6px}
 .acts{font-family:ui-monospace,Consolas,monospace;font-size:12.5px;
       max-height:230px;overflow:auto;white-space:pre;color:#c9d1d9}
 #log{font-family:ui-monospace,Consolas,monospace;font-size:12px;color:#8b94a3;
      max-height:110px;overflow:auto;white-space:pre-wrap}
 .warnbox{background:#4a2d00;border:1px solid #7a4a00;border-radius:8px;
          padding:8px;font-size:13px;color:#ffce7a;margin-top:6px}
</style></head><body>
<header>
  <h1>赛前标定 · 选启停区 + 点障碍 → 规划</h1>
  <span class="tag" id="tag">—</span>
</header>
<main>
  <div class="left">
    <div class="card">
      <h2>场地图（点槽位=判为有障碍，再点=取消）</h2>
      <canvas id="cv" width="760" height="760"></canvas>
      <div class="hint">● 空槽位   ✕ 有障碍   ▭ 淡黄禁区（禁入）   ⬛ 环区/转盘   ▶ 起点</div>
    </div>
    <div class="card">
      <h2>动作序列</h2>
      <div class="acts" id="acts">（还没规划）</div>
    </div>
  </div>
  <div class="right">
    <div class="card">
      <h2>① 出发区</h2>
      <button id="b_s1" onclick="setStart(1)">启停区1（右上）</button>
      <button id="b_s2" onclick="setStart(2)">启停区2（右下）</button>
    </div>
    <div class="card">
      <h2>①b 车摆好后车头朝哪</h2>
      <button id="h_0"   onclick="setHead(0)">朝上（原料区）</button>
      <button id="h_180" onclick="setHead(180)">朝下（场地底部）</button>
      <button id="h_90"  onclick="setHead(90)">朝左</button>
      <button id="h_270" onclick="setHead(270)">朝右</button>
      <div class="hint">选对了 → 第一动作不用白转 180°。</div>
    </div>
    <div class="card">
      <h2>② 障碍槽位（选 2 个）</h2>
      <div class="kv"><span>已选</span><b id="v_blk">—</b></div>
      <button class="bad" onclick="clearBlk()">清空槽位</button>
    </div>
    <div class="card">
      <h2>③ 规划 / 生成 / 跑图</h2>
      <button class="pri" onclick="doPlan()">规划路线</button>
      <button class="ok" onclick="doEmit()">生成 route_gen.py</button>
      <button onclick="doRun()">开始跑图（需回车确认）</button>
      <div class="kv"><span>总路程</span><b id="v_total">—</b></div>
      <div class="kv"><span>动作数</span><b id="v_n">—</b></div>
      <div id="warn"></div>
    </div>
    <div class="card">
      <h2>日志</h2>
      <div id="log">—</div>
    </div>
  </div>
</main>
<script>
const $=id=>document.getElementById(id);
const cv=$('cv'), ctx=cv.getContext('2d');
const W=cv.width, H=cv.height, PAD=26;
const FIELD=2400;
const S=(W-PAD*2)/FIELD;               // px per mm
const MX=x=>PAD+(x+FIELD/2)*S;
const MY=y=>PAD+(FIELD/2-y)*S;         // y 向上
const RM=mm=>mm*S;

let ST={start:1, blocked:[], plan:null, err:null, log:[], inflate:155};

const SLOTS=__SLOTS__;
const STARTS=__STARTS__;
const YELLOW=__YELLOW__;
const RINGAREAS=__RINGAREAS__;
const TURNTABLE=__TURNTABLE__;

function draw(){
  ctx.clearRect(0,0,W,H);
  // 场地底
  ctx.fillStyle='#1c2029';
  ctx.fillRect(MX(-1200), MY(1200), RM(2400), RM(2400));
  ctx.strokeStyle='#2e3848'; ctx.lineWidth=2;
  ctx.strokeRect(MX(-1200), MY(1200), RM(2400), RM(2400));

  // 黄区
  YELLOW.forEach(z=>{
    ctx.fillStyle='#3a3a1e';
    ctx.strokeStyle='#8a8a3a';
    ctx.fillRect(MX(z.x-z.w/2), MY(z.y+z.h/2), RM(z.w), RM(z.h));
    ctx.strokeRect(MX(z.x-z.w/2), MY(z.y+z.h/2), RM(z.w), RM(z.h));
  });

  // 环区
  RINGAREAS.forEach(a=>{
    ctx.fillStyle='#20262f';
    ctx.strokeStyle='#4a5568';
    const w = a.axis==='x' ? 580 : 150;
    const h = a.axis==='x' ? 150 : 580;
    ctx.fillRect(MX(a.x-w/2), MY(a.y+h/2), RM(w), RM(h));
    ctx.strokeRect(MX(a.x-w/2), MY(a.y+h/2), RM(w), RM(h));
    ctx.fillStyle='#6b7688'; ctx.font='11px sans-serif';
    ctx.fillText(a.name, MX(a.x-w/2)+3, MY(a.y+h/2)-3);
    // 3 个环
    for(let k=1;k<=3;k++){
      const off=k===1?-150:k===3?150:0;
      const rx=a.axis==='x'?a.x+off:a.x;
      const ry=a.axis==='x'?a.y:a.y+off;
      ctx.beginPath(); ctx.arc(MX(rx),MY(ry),RM(42),0,7);
      ctx.strokeStyle='#5a6478'; ctx.stroke();
    }
  });

  // 转盘
  ctx.beginPath();
  ctx.arc(MX(TURNTABLE.x), MY(TURNTABLE.y), RM(150), 0, 7);
  ctx.fillStyle='#20262f'; ctx.fill();
  ctx.strokeStyle='#5a6478'; ctx.stroke();
  ctx.fillStyle='#6b7688'; ctx.font='11px sans-serif';
  ctx.fillText('原料区', MX(TURNTABLE.x)-18, MY(TURNTABLE.y)-RM(150)-5);

  // 规划路线
  if(ST.plan){
    const cols=['#ffd166','#06d6a0','#118ab2','#ef476f','#c77dff'];
    ST.plan.stages.forEach((st,i)=>{
      ctx.strokeStyle=cols[i%cols.length];
      ctx.lineWidth=3; ctx.beginPath();
      st.path.forEach((p,k)=>{
        if(k===0) ctx.moveTo(MX(p[0]),MY(p[1]));
        else ctx.lineTo(MX(p[0]),MY(p[1]));
      });
      ctx.stroke();
      // 终点标记
      const e=st.path[st.path.length-1];
      ctx.fillStyle=cols[i%cols.length];
      ctx.beginPath(); ctx.arc(MX(e[0]),MY(e[1]),6,0,7); ctx.fill();
      ctx.font='bold 12px sans-serif';
      ctx.fillText(String(i+1), MX(e[0])+8, MY(e[1])-8);
    });
  }

  // 启停区
  STARTS.forEach(z=>{
    const sel = (z.id===ST.start);
    ctx.fillStyle = sel?'#1f6feb':'#1b2735';
    ctx.strokeStyle = sel?'#63a9ff':'#3a4a60';
    ctx.lineWidth = sel?3:1.5;
    ctx.fillRect(MX(z.x-150), MY(z.y+150), RM(300), RM(300));
    ctx.strokeRect(MX(z.x-150), MY(z.y+150), RM(300), RM(300));
    ctx.fillStyle= sel?'#fff':'#7c8aa0'; ctx.font='bold 12px sans-serif';
    ctx.fillText('起'+z.id, MX(z.x)-10, MY(z.y)+4);
    if(sel){ // 起点箭头朝 +Y
      ctx.strokeStyle='#fff'; ctx.lineWidth=2;
      ctx.beginPath();
      ctx.moveTo(MX(z.x), MY(z.y)-RM(20));
      ctx.lineTo(MX(z.x), MY(z.y)+RM(35));
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(MX(z.x)-RM(12), MY(z.y)-RM(8));
      ctx.lineTo(MX(z.x), MY(z.y)-RM(28));
      ctx.lineTo(MX(z.x)+RM(12), MY(z.y)-RM(8));
      ctx.stroke();
    }
  });

  // 障碍槽位
  SLOTS.forEach(s=>{
    const on = ST.blocked.includes(s.id);
    ctx.beginPath(); ctx.arc(MX(s.x),MY(s.y), on?13:9, 0, 7);
    ctx.fillStyle = on?'#e74c3c':'#33415a';
    ctx.fill();
    ctx.strokeStyle = on?'#ff8b7d':'#4a5a75';
    ctx.lineWidth=2; ctx.stroke();
    ctx.fillStyle = on?'#fff':'#8b94a3'; ctx.font='bold 11px sans-serif';
    ctx.fillText(String(s.id), MX(s.x)+ (on?15:11), MY(s.y)+4);
    if(on){
      ctx.strokeStyle='#fff'; ctx.lineWidth=2.5;
      ctx.beginPath();
      ctx.moveTo(MX(s.x)-6,MY(s.y)-6); ctx.lineTo(MX(s.x)+6,MY(s.y)+6);
      ctx.moveTo(MX(s.x)+6,MY(s.y)-6); ctx.lineTo(MX(s.x)-6,MY(s.y)+6);
      ctx.stroke();
    }
  });
}

function hit(ev){
  const r=cv.getBoundingClientRect();
  const px=(ev.clientX-r.left)*W/r.width;
  const py=(ev.clientY-r.top)*H/r.height;
  const x=(px-PAD)/S-FIELD/2;
  const y=FIELD/2-(py-PAD)/S;
  // 先判槽位（命中半径 22px ≈ 触摸友好）
  let best=null, bd=1e9;
  SLOTS.forEach(s=>{
    const d=Math.hypot(MX(s.x)-px, MY(s.y)-py);
    if(d<22 && d<bd){ bd=d; best=s; }
  });
  if(best) return {kind:'slot', id:best.id};
  // 再判启停区
  for(const z of STARTS){
    if(Math.abs(x-z.x)<=150 && Math.abs(y-z.y)<=150) return {kind:'start', id:z.id};
  }
  return null;
}
cv.addEventListener('click', ev=>{
  const h=hit(ev);
  if(!h) return;
  if(h.kind==='slot') toggleBlk(h.id);
  else setStart(h.id);
});

async function post(u,d){
  const r=await fetch(u,{method:'POST',headers:{'Content-Type':'application/json'},
                         body:JSON.stringify(d||{})});
  return await r.json();
}
async function setStart(id){ await post('/api/start',{id:id}); await pull(); }
async function setHead(d){ await post('/api/heading',{deg:d}); await pull(); }
async function toggleBlk(id){
  const on=ST.blocked.includes(id);
  await post('/api/block',{id:id,on:!on}); await pull();
}
async function clearBlk(){ await post('/api/clear',{}); await pull(); }
async function doPlan(){ await post('/api/plan',{}); await pull(); }
async function doEmit(){
  const j=await post('/api/emit',{});
  $('warn').innerHTML = j.ok
    ? '<div class="warnbox">已生成 '+j.path+'<br>跑它：<code>python3 -u route_gen.py</code></div>'
    : '<div class="warnbox">生成失败：'+j.err+'</div>';
  await pull();
}
async function doRun(){
  const j=await post('/api/run',{});
  $('warn').innerHTML = j.ok
    ? '<div class="warnbox">已在终端启动（到终端按回车确认）<br>'+j.hint+'</div>'
    : '<div class="warnbox">启动失败：'+j.err+'<br>请手动在终端跑：<code>python3 -u route_gen.py</code></div>';
  await pull();
}

async function pull(){
  try{
    const j=await fetch('/api/state').then(r=>r.json());
    ST=j;
    draw();
    $('v_blk').textContent = j.blocked.length? j.blocked.join(', ') : '（未选）';
    $('v_blk').className = j.blocked.length===2?'':'warn';
    $('b_s1').className = j.start===1?'ok':'';
    $('b_s2').className = j.start===2?'ok':'';
    [0,90,180,270].forEach(d=>{
      const el=$('h_'+d); if(el) el.className = (Math.round(j.heading||0)===d)?'ok':'';
    });
    $('tag').textContent = '启停区'+j.start+' · 障碍'+(j.blocked.length?j.blocked.join(','):'无')
                          + ' · 车头'+Math.round(j.heading||0)+'°'
                          + (j.plan?' · 已规划':' · 未规划');
    if(j.plan){
      $('v_total').textContent = (j.plan.total/1000).toFixed(2)+' m';
      $('v_n').textContent = j.plan.actions.length;
      const nm={spin_closed:'转',fwd:'进',right:'横',heading_fix:'纠'};
      $('acts').textContent = j.plan.actions.map((a,i)=>
         (i+1+'.').padEnd(4)+nm[a[0]]+' '+
         (a[0]==='heading_fix'?'—':(a[0]==='spin_closed'?a[1].toFixed(1)+'°':a[1].toFixed(0)+'mm'))
      ).join('\n');
      $('warn').innerHTML = (j.plan.problems&&j.plan.problems.length)
        ? '<div class="warnbox">⚠ '+j.plan.problems.slice(0,2).join('<br>')+'</div>' : '';
    } else {
      $('v_total').textContent='—'; $('v_n').textContent='—';
      $('acts').textContent = j.err? ('规划失败: '+j.err) : '（还没规划）';
      if(j.err) $('warn').innerHTML='<div class="warnbox">'+j.err+'</div>';
    }
    $('log').textContent = (j.log||[]).slice(-12).join('\n') || '—';
  }catch(e){}
}
setInterval(pull, 1200); pull();
</script></body></html>"""


def render_page():
    js = dict(
        __SLOTS__=json.dumps([dict(id=s["id"], x=s["x"], y=s["y"]) for s in F.SLOTS]),
        __STARTS__=json.dumps([dict(id=k, x=v["x"], y=v["y"])
                               for k, v in F.START_ZONES.items()]),
        __YELLOW__=json.dumps([dict(x=z["x"], y=z["y"], w=z["w"], h=z["h"])
                               for z in F.YELLOW_ZONES]),
        __RINGAREAS__=json.dumps([dict(name=k, x=v["x"], y=v["y"], axis=v["axis"])
                                  for k, v in F.RING_AREAS.items()]),
        __TURNTABLE__=json.dumps(dict(x=F.TURNTABLE["x"], y=F.TURNTABLE["y"])),
    )
    p = PAGE
    for k, v in js.items():
        p = p.replace(k, v)
    return p


# ===========================================================================
class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="text/html; charset=utf-8"):
        if isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except Exception:                                  # noqa: BLE001
            pass

    def _json(self, o):
        self._send(200, json.dumps(o, ensure_ascii=False),
                   "application/json; charset=utf-8")

    def do_GET(self):
        p = self.path.split("?")[0]
        if p == "/":
            return self._send(200, render_page())
        if p == "/api/state":
            with LOCK:
                d = dict(STATE)
            return self._json(d)
        return self._send(404, "not found")

    def do_POST(self):
        p = self.path.split("?")[0]
        n = int(self.headers.get("Content-Length") or 0)
        try:
            b = json.loads(self.rfile.read(n) or b"{}")
        except Exception:                                  # noqa: BLE001
            b = {}

        if p == "/api/start":
            with LOCK:
                STATE["start"] = int(b.get("id") or 1)
            refresh_plan()
            return self._json(dict(ok=True))

        if p == "/api/block":
            sid = int(b.get("id") or 0)
            on = bool(b.get("on"))
            with LOCK:
                cur = set(int(x) for x in STATE["blocked"])
                if on:
                    cur.add(sid)
                else:
                    cur.discard(sid)
                STATE["blocked"] = sorted(cur)
            refresh_plan()
            return self._json(dict(ok=True))

        if p == "/api/heading":
            with LOCK:
                STATE["heading"] = float(b.get("deg") or 0.0)
            refresh_plan()
            return self._json(dict(ok=True))

        if p == "/api/clear":
            with LOCK:
                STATE["blocked"] = []
            refresh_plan()
            return self._json(dict(ok=True))

        if p == "/api/plan":
            refresh_plan()
            return self._json(dict(ok=True))

        if p == "/api/emit":
            with LOCK:
                plan = STATE["plan"]
                start = STATE["start"]
                blocks = list(STATE["blocked"])
            if not plan:
                return self._json(dict(ok=False, err="先规划路线"))
            res = RP.plan(start, blocks, heading0=float(STATE.get("heading", 0.0)))
            if not res["ok"]:
                return self._json(dict(ok=False, err=res["err"]))
            try:
                RP.emit_script(res, start, blocks, GEN_PATH)
                log("已生成 %s" % GEN_PATH)
                return self._json(dict(ok=True, path=GEN_PATH))
            except Exception as e:                         # noqa: BLE001
                return self._json(dict(ok=False, err=repr(e)))

        if p == "/api/run":
            if not os.path.exists(GEN_PATH):
                return self._json(dict(ok=False, err="还没有 route_gen.py，先点『生成』"))
            env = os.environ.copy()
            env.setdefault("DISPLAY", ":0")
            env.setdefault("XAUTHORITY", "/var/run/lightdm/root/:0")
            py = sys.executable or "python3"
            script = "cd %s && %s -u route_gen.py; echo; echo '按回车关闭'; read x" % (
                HERE, py)
            cands = [
                ["x-terminal-emulator", "-e", "bash", "-lc", script],
                ["gnome-terminal", "--", "bash", "-lc", script],
                ["xfce4-terminal", "-e", "bash -lc '%s'" % script],
                ["xterm", "-e", "bash", "-lc", script],
            ]
            for cmd in cands:
                try:
                    subprocess.Popen(cmd, env=env,
                                     stdout=subprocess.DEVNULL,
                                     stderr=subprocess.DEVNULL)
                    log("已在终端启动: %s" % cmd[0])
                    return self._json(dict(
                        ok=True,
                        hint="已在桌面新终端里启动（到那个窗口按回车才真的走）",
                        term=cmd[0]))
                except Exception:                          # noqa: BLE001
                    continue
            log("没有可用终端，提示手跑")
            return self._json(dict(
                ok=False,
                err="找不到终端模拟器（x-terminal-emulator / gnome-terminal / xterm）",
                hint="终端执行：cd /root/VisualBot2 && python3 -u route_gen.py"))

        return self._send(404, "not found")


# ===========================================================================
def main():
    ap = argparse.ArgumentParser(description="赛前标定台（选启停区 + 点障碍 + 规划）")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--open", action="store_true",
                    help="自动在 RDK 桌面打开浏览器（需 DISPLAY=:0）")
    a = ap.parse_args()

    print("=" * 72)
    print(" 赛前标定台 · 选启停区 + 点障碍 + 规划路线")
    print("=" * 72)
    refresh_plan()

    srv = ThreadingHTTPServer((a.host, a.port), H)
    url = "http://127.0.0.1:%d/" % a.port
    print()
    print(" 浏览器打开： %s" % url)
    print("   RDK 本机（HDMI 屏）: %s" % url)
    print("   笔记本            : http://<板子IP>:%d/" % a.port)
    if a.open:
        # ★在车上的 HDMI 触摸屏全屏显示（kiosk），不是让你开电脑
        env = os.environ.copy()
        env.setdefault("DISPLAY", ":0")
        env.setdefault("XAUTHORITY", "/var/run/lightdm/root/:0")
        cands = [
            ["chromium-browser", "--kiosk", "--app=%s" % url],
            ["chromium", "--kiosk", "--app=%s" % url],
            ["google-chrome", "--kiosk", "--app=%s" % url],
            ["firefox", "-kiosk", url],
            ["xdg-open", url],
        ]
        done = None
        for cmd in cands:
            try:
                subprocess.Popen(cmd, env=env,
                                 stdout=subprocess.DEVNULL,
                                 stderr=subprocess.DEVNULL)
                done = cmd[0]
                break
            except Exception:                              # noqa: BLE001
                continue
        if done:
            print(" 已在车上的屏幕全屏打开（%s --kiosk）" % done)
            print(" 退出全屏：F11 或 Alt+F4")
        else:
            print(" !! 没找到浏览器。手动在车上的屏打开：")
            print("    DISPLAY=:0 xdg-open %s" % url)
    print()
    print(" Ctrl+C 退出")
    print("=" * 72)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\nbye")
    finally:
        srv.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())

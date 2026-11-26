#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
calib_ui.py —— 相机标定 Web 界面（HDMI 触摸屏 / 笔记本浏览器都能用）
===============================================================================
用来标定"下视相机"（作业相机 = /dev/video2）的三个关键参数，全部存进
cam_calib.json：

  ① px_per_mm   —— 像素↔毫米比例。★圆环对位的地基，错了所有 Δx/Δy 按比例错
  ② 转盘圆心/半径 —— 转盘停转检测、物料极坐标要用
  ③ 环心像素     —— 圆环对位的基准点（可选）

★为什么必须标 px_per_mm
    骨架里是占位值 2.5。若实际是 2.1，则"算出来偏 5mm"实际偏了 5×2.5/2.1=5.95mm
    → 1 环（容差仅 1.5mm）永远拿不到，直接丢掉 15 分/件。

★怎么标 px_per_mm（不用尺子）
    把**转盘（φ300mm）**或**A4 纸（210mm 长边）**放到下视相机正下方，
    在页面上点它的左边缘和右边缘两点，输入真实毫米数（默认 300）即可。

--------------------------------------------------------------------------
用法
--------------------------------------------------------------------------
    cd /root/VisualBot2

    # 默认：下视相机 = /dev/video2，端口 8093
    python3 -u calib_ui.py

    # 指定相机 / 端口
    python3 -u calib_ui.py --cam 2 --port 8093

    # 浏览器（RDK 的 HDMI 屏上，或笔记本）
    http://127.0.0.1:8093/          ← RDK 本机
    http://<板子IP>:8093/           ← 笔记本

★跑之前先停掉占用相机的程序：  pkill -f monitor_ui ; pkill -f route_main
===============================================================================
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    import cv2
except ImportError:
    sys.exit("缺少 cv2：sudo apt install -y python3-opencv")

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_PATH = os.path.join(HERE, "cam_calib.json")


# ===========================================================================
# 相机：后台线程持续取帧，页面只拿最新帧
# ===========================================================================
class Cam:
    def __init__(self, idx, w=1280, h=720):
        self.idx = idx
        self.cap = None
        self.err = None
        for how in ("index", "path"):
            try:
                cap = (cv2.VideoCapture(idx, cv2.CAP_V4L2) if how == "index"
                       else cv2.VideoCapture("/dev/video%d" % idx, cv2.CAP_V4L2))
            except Exception as e:                             # noqa: BLE001
                self.err = repr(e)
                continue
            if cap is not None and cap.isOpened():
                self.cap = cap
                print("[cam] /dev/video%d 已打开（%s）" % (idx, how), flush=True)
                break
            if cap is not None:
                cap.release()
        if self.cap is None:
            self.err = self.err or ("/dev/video%d 打不开（被占用或不存在）" % idx)
            print("[cam] !! " + self.err, flush=True)
            return
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)
        self._frame = None
        self._ts = 0.0
        self._lock = threading.Lock()
        self._alive = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self._alive:
            ok, f = self.cap.read()
            if ok and f is not None:
                with self._lock:
                    self._frame = f
                    self._ts = time.time()
            else:
                time.sleep(0.01)

    def read(self):
        with self._lock:
            return (None if self._frame is None else self._frame.copy()), self._ts

    def close(self):
        self._alive = False
        try:
            if self.cap is not None:
                self.cap.release()
        except Exception:                                      # noqa: BLE001
            pass


CAM = None
OVERLAY = []          # 已标定的点，画在预览图上 [(x,y,'label')]


# ===========================================================================
# 标定数据
# ===========================================================================
def load_calib():
    if os.path.exists(CALIB_PATH):
        try:
            return json.load(open(CALIB_PATH, encoding="utf-8"))
        except Exception:                                      # noqa: BLE001
            pass
    return {}


def save_calib(d):
    json.dump(d, open(CALIB_PATH, "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)


# ===========================================================================
# 页面
# ===========================================================================
PAGE = r"""<!doctype html><html lang="zh-CN"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>相机标定 · 2026智能搬运</title>
<style>
 :root{--bg:#12151b;--fg:#e8eaed;--mut:#8b94a3;--acc:#2ecc71;--warn:#f39c12;--bad:#e74c3c;}
 *{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
 body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.5 -apple-system,"Segoe UI","Microsoft YaHei",sans-serif}
 header{padding:10px 16px;background:#1a1f28;border-bottom:1px solid #2a3140;display:flex;
        align-items:center;gap:16px;flex-wrap:wrap}
 h1{font-size:17px;margin:0;font-weight:600}
 .tag{font-size:12px;color:var(--mut)}
 main{display:flex;gap:14px;padding:14px;flex-wrap:wrap}
 .left{flex:1 1 620px;min-width:320px}
 .right{flex:0 0 340px;min-width:300px}
 .card{background:#1a1f28;border:1px solid #2a3140;border-radius:10px;padding:12px;margin-bottom:12px}
 .card h2{font-size:14px;margin:0 0 10px;color:#c9d1d9;font-weight:600}
 #wrap{position:relative;background:#000;border-radius:8px;overflow:hidden}
 #img{display:block;width:100%;height:auto;user-select:none;cursor:crosshair}
 .dot{position:absolute;width:20px;height:20px;border:2px solid #fff;border-radius:50%;
      transform:translate(-50%,-50%);pointer-events:none;box-shadow:0 0 0 2px #000}
 button{background:#232a36;color:var(--fg);border:1px solid #333c4c;border-radius:8px;
        padding:11px 14px;font-size:15px;cursor:pointer;min-height:46px;width:100%;margin:6px 0}
 button:hover{background:#2c3644}
 button.on{background:#1e5c3a;border-color:var(--acc)}
 button.pri{background:#1f6feb;border-color:#2f81f7}
 button.bad{background:#6b2222;border-color:#a33}
 input{width:100%;background:#0e1116;color:var(--fg);border:1px solid #333c4c;
       border-radius:8px;padding:11px;font-size:15px;min-height:46px}
 .row{display:flex;gap:8px}
 .row>*{flex:1}
 .kv{display:flex;justify-content:space-between;padding:5px 0;border-bottom:1px dashed #252c38;font-size:14px}
 .kv b{color:var(--acc);font-weight:600}
 .hint{font-size:13px;color:var(--mut);margin-top:8px}
 .big{font-size:22px;font-weight:700;color:var(--acc)}
 .bad{color:var(--bad)} .warn{color:var(--warn)}
</style></head><body>
<header>
  <h1>相机标定</h1>
  <span class="tag" id="camtag">相机: —</span>
  <span class="tag" id="ftag">帧率: —</span>
</header>
<main>
  <div class="left">
    <div class="card">
      <h2>预览（点击图上取点）</h2>
      <div id="wrap"><img id="img" src="/frame.jpg"><div id="dots"></div></div>
      <div class="hint" id="clickhint">当前模式：未选</div>
    </div>
  </div>
  <div class="right">
    <div class="card">
      <h2>① 像素↔毫米（最重要）</h2>
      <p class="hint">把<b>转盘(φ300)</b>或<b>A4长边(210mm)</b>放到镜头正下方，
         点它的<b>左边缘</b>和<b>右边缘</b>两点。</p>
      <button id="b_pxmm" onclick="setMode('pxmm')">开始取点（2 点）</button>
      <div class="row" style="margin-top:6px">
        <input id="refmm" type="number" value="300" step="1" placeholder="真实毫米">
        <button style="flex:0 0 110px" onclick="commitPxmm()" class="pri">计算</button>
      </div>
      <div class="kv"><span>px_per_mm</span><b id="v_pxmm">—</b></div>
      <div class="kv"><span>视野估宽</span><b id="v_fov">—</b></div>
    </div>

    <div class="card">
      <h2>② 转盘圆心与半径</h2>
      <p class="hint">点转盘<b>圆心</b>，再点<b>边缘</b>一点。</p>
      <button id="b_tt" onclick="setMode('turntable')">开始取点（2 点）</button>
      <div class="kv"><span>圆心(px)</span><b id="v_ttc">—</b></div>
      <div class="kv"><span>半径(px)</span><b id="v_ttr">—</b></div>
      <div class="kv"><span>半径(mm)</span><b id="v_ttmm">—</b></div>
    </div>

    <div class="card">
      <h2>③ 环心（可选）</h2>
      <p class="hint">把环板放到镜头下，点三个环心。</p>
      <button id="b_ring" onclick="setMode('ring')">开始取点（3 点）</button>
      <div class="kv"><span>已取</span><b id="v_ring">0 / 3</b></div>
    </div>

    <div class="card">
      <h2>保存 / 重置</h2>
      <button class="pri" onclick="doSave()">保存到 cam_calib.json</button>
      <button class="bad" onclick="doReset()">清空所有取点</button>
      <div class="hint" id="msg"></div>
    </div>
  </div>
</main>
<script>
let mode=null, pts=[], W=0, H=0;
const $=id=>document.getElementById(id);
const M={pxmm:{n:2,name:'像素↔毫米',btn:'b_pxmm'},
         turntable:{n:2,name:'转盘圆心/半径',btn:'b_tt'},
         ring:{n:3,name:'环心',btn:'b_ring'}};

function setMode(m){
  mode=m; pts=[];
  for(const k in M) $(M[k].btn).classList.toggle('on', k===m);
  $('clickhint').textContent = m ? ('当前模式：'+M[m].name+'　还需 '+(M[m].n-pts.length)+' 点')
                                 : '当前模式：未选';
  drawDots();
}
$('img').addEventListener('click', e=>{
  if(!mode) return;
  const im=e.target, r=im.getBoundingClientRect();
  const x=Math.round((e.clientX-r.left)/r.width*im.naturalWidth);
  const y=Math.round((e.clientY-r.top)/r.height*im.naturalHeight);
  if(pts.length>=M[mode].n) pts=[];
  pts.push([x,y]);
  $('clickhint').textContent='当前模式：'+M[mode].name+'　还需 '+(M[mode].n-pts.length)+' 点';
  drawDots();
});
function drawDots(){
  const box=$('dots'); box.innerHTML='';
  const im=$('img'), r=im.getBoundingClientRect();
  const sc = im.naturalWidth ? r.width/im.naturalWidth : 1;
  pts.forEach((p,i)=>{
    const d=document.createElement('div'); d.className='dot';
    d.style.left=(p[0]*sc)+'px'; d.style.top=(p[1]*sc)+'px';
    d.style.borderColor = ['#2ecc71','#f39c12','#4aa3ff'][i%3];
    box.appendChild(d);
  });
}
async function post(u,d){
  const r=await fetch(u,{method:'POST',headers:{'Content-Type':'application/json'},
                         body:JSON.stringify(d||{})});
  return await r.json();
}
async function commitPxmm(){
  if(pts.length<2){ $('msg').textContent='先点 2 个点'; return; }
  const ref=parseFloat($('refmm').value||'0');
  const j=await post('/api/pxmm',{p1:pts[0],p2:pts[1],ref_mm:ref});
  if(j.ok){ $('v_pxmm').textContent=j.px_per_mm; $('v_fov').textContent=j.fov_mm+' mm';
            $('msg').textContent='已算 px_per_mm = '+j.px_per_mm+'（记得点保存）';
            $('v_pxmm').className=''; pts=[]; drawDots(); refresh(); }
  else { $('msg').textContent='失败: '+j.err; }
}
$('b_tt').addEventListener('click', async ()=>setMode('turntable'));
async function commitTT(){
  if(pts.length<2){ await post('/api/turntable',{}); return; }
}
$('img').addEventListener('click', async e=>{
  if(mode==='turntable' && pts.length===2){
    const j=await post('/api/turntable',{center:pts[0],edge:pts[1]});
    if(j.ok){ $('v_ttc').textContent=j.center.join(', ');
              $('v_ttr').textContent=j.radius_px;
              $('v_ttmm').textContent=j.radius_mm;
              $('msg').textContent='转盘已标（记得保存）'; }
    else $('msg').textContent='失败: '+j.err;
  }
  if(mode==='ring' && pts.length===3){
    const j=await post('/api/ring',{pts:pts});
    if(j.ok){ $('msg').textContent='环心已存（记得保存）'; $('v_ring').textContent='3 / 3'; }
    else $('msg').textContent='失败: '+j.err;
  }
});
async function doSave(){ const j=await post('/api/save',{});
  $('msg').textContent = j.ok ? ('已保存 -> '+j.path) : ('失败: '+j.err); }
async function doReset(){ await post('/api/reset',{}); location.reload(); }

async function refresh(){
  const j=await fetch('/api/state').then(r=>r.json());
  $('camtag').textContent='相机: '+(j.cam||'—');
  $('ftag').textContent='帧率: '+(j.fps||'—');
  if(j.calib){
    const c=j.calib;
    if(c.px_per_mm) $('v_pxmm').textContent=c.px_per_mm;
    if(c.px_per_mm) $('v_fov').textContent=Math.round(1280/c.px_per_mm)+' mm';
    if(c.turntable){ $('v_ttc').textContent=c.turntable.center.join(', ');
      $('v_ttr').textContent=c.turntable.radius_px;
      $('v_ttmm').textContent=c.turntable.radius_mm; }
    if(c.rings) $('v_ring').textContent=c.rings.length+' / 3';
  }
}
setInterval(()=>{ const t=Date.now(); $('img').src='/frame.jpg?t='+t; }, 350);
setInterval(refresh, 1200);
refresh();
window.addEventListener('resize', drawDots);
</script></body></html>"""


# ===========================================================================
# HTTP 服务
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
        except Exception:                                      # noqa: BLE001
            pass

    def _json(self, obj):
        self._send(200, json.dumps(obj, ensure_ascii=False),
                   "application/json; charset=utf-8")

    def do_GET(self):
        p = self.path.split("?")[0]
        if p == "/":
            return self._send(200, PAGE)
        if p == "/frame.jpg":
            if CAM is None or CAM.cap is None:
                return self._send(503, b"", "image/jpeg")
            fr, _ = CAM.read()
            if fr is None:
                return self._send(503, b"", "image/jpeg")
            # 画已标定点
            for (x, y, lab) in OVERLAY:
                cv2.drawMarker(fr, (int(x), int(y)), (0, 255, 0),
                               cv2.MARKER_CROSS, 30, 2)
                cv2.putText(fr, lab, (int(x) + 8, int(y) - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            ok, buf = cv2.imencode(".jpg", fr, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if not ok:
                return self._send(500, b"", "image/jpeg")
            return self._send(200, buf.tobytes(), "image/jpeg")
        if p == "/api/state":
            c = load_calib()
            return self._json(dict(
                cam=("/dev/video%d" % CAM.idx) if (CAM and CAM.cap) else None,
                err=(CAM.err if CAM else None),
                calib=c or None))
        return self._send(404, "not found")

    def do_POST(self):
        p = self.path.split("?")[0]
        n = int(self.headers.get("Content-Length") or 0)
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
        except Exception:                                      # noqa: BLE001
            body = {}
        c = load_calib()

        if p == "/api/pxmm":
            try:
                x1, y1 = body["p1"]
                x2, y2 = body["p2"]
                ref = float(body.get("ref_mm") or 0)
                if ref <= 0:
                    return self._json(dict(ok=False, err="真实毫米必须 > 0"))
                dpx = ((x2 - x1) ** 2 + (y2 - y1) ** 2) ** 0.5
                if dpx < 5:
                    return self._json(dict(ok=False, err="两点太近"))
                ppm = dpx / ref
                c["px_per_mm"] = round(ppm, 4)
                c["px_per_mm_ref_mm"] = ref
                c["px_per_mm_dist_px"] = round(dpx, 2)
                save_calib(c)                    # ★立即落盘：后续②③要读它
                w = 1280
                return self._json(dict(ok=True, px_per_mm=c["px_per_mm"],
                                       fov_mm=round(w / ppm, 1)))
            except Exception as e:                             # noqa: BLE001
                return self._json(dict(ok=False, err=repr(e)))

        if p == "/api/turntable":
            try:
                cx, cy = body["center"]
                ex, ey = body["edge"]
                rpx = ((ex - cx) ** 2 + (ey - cy) ** 2) ** 0.5
                ppm = c.get("px_per_mm")
                if not ppm:
                    return self._json(dict(ok=False, err="先标 ① px_per_mm"))
                c["turntable"] = dict(center=[int(cx), int(cy)],
                                      radius_px=round(rpx, 1),
                                      radius_mm=round(rpx / ppm, 1))
                save_calib(c)                    # ★立即落盘
                return self._json(dict(ok=True, center=[int(cx), int(cy)],
                                       radius_px=round(rpx, 1),
                                       radius_mm=round(rpx / ppm, 1)))
            except Exception as e:                             # noqa: BLE001
                return self._json(dict(ok=False, err=repr(e)))

        if p == "/api/ring":
            try:
                c["rings"] = [[int(x), int(y)] for x, y in body["pts"]]
                save_calib(c)                    # ★立即落盘
                return self._json(dict(ok=True))
            except Exception as e:                             # noqa: BLE001
                return self._json(dict(ok=False, err=repr(e)))

        if p == "/api/save":
            try:
                save_calib(c)
                return self._json(dict(ok=True, path=CALIB_PATH))
            except Exception as e:                             # noqa: BLE001
                return self._json(dict(ok=False, err=repr(e)))

        if p == "/api/reset":
            try:
                if os.path.exists(CALIB_PATH):
                    os.remove(CALIB_PATH)
                del OVERLAY[:]
                return self._json(dict(ok=True))
            except Exception as e:                             # noqa: BLE001
                return self._json(dict(ok=False, err=repr(e)))

        return self._send(404, "not found")


# ===========================================================================
def main():
    global CAM
    ap = argparse.ArgumentParser(description="相机标定 Web 界面")
    ap.add_argument("--cam", type=int, default=2, help="相机编号（默认 2 = 作业/下视）")
    ap.add_argument("--port", type=int, default=8093)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--no-cam", action="store_true", help="不开相机（只测网页）")
    a = ap.parse_args()

    print("=" * 70)
    print(" 相机标定 Web 界面")
    print("=" * 70)
    print(" ★跑之前先停掉占用相机的程序：")
    print("     pkill -f monitor_ui ; pkill -f route_main ; sleep 1")
    print()

    if not a.no_cam:
        CAM = Cam(a.cam)
    else:
        CAM = type("X", (), dict(cap=None, err="--no-cam", idx=a.cam,
                                 read=lambda self: (None, 0), close=lambda self: None))()

    c = load_calib()
    if c.get("px_per_mm"):
        print("[calib] 已有标定：px_per_mm = %.4f" % c["px_per_mm"])

    srv = ThreadingHTTPServer((a.host, a.port), H)
    print()
    print(" 打开浏览器：")
    print("   RDK 本机（HDMI 屏）: http://127.0.0.1:%d/" % a.port)
    print("   笔记本             : http://<板子IP>:%d/" % a.port)
    print(" 标定结果存到: %s" % CALIB_PATH)
    print(" Ctrl+C 退出")
    print("=" * 70)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\nbye")
    finally:
        srv.server_close()
        if CAM:
            CAM.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())

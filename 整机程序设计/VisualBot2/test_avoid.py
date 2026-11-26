#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
test_avoid.py —— 前视相机 · 避障算法【浏览器实时画面】实测台
===============================================================================
把骨架 `vision_skeleton.py` 的 `ObstacleFinder` / `RegionClassifier` 接到
前视相机上，实时把结果画在画面上，推到浏览器里看。**三个门限做成页面滑块**，
边看边拖，不用改代码重启。

--------------------------------------------------------------------------
两个模式
--------------------------------------------------------------------------
    python3 -u test_avoid.py               # ★Web 实时画面（默认）
        RDK 的 HDMI 屏:  http://127.0.0.1:8094/
        笔记本     :    http://<板子IP>:8094/

    python3 -u test_avoid.py --text         # 终端文字模式（没有浏览器时用）

--------------------------------------------------------------------------
Web 页面上能看到
--------------------------------------------------------------------------
    · 实时画面（MJPEG，约 15~30 fps）
    · 画面里：绿圈=命中的障碍（带面积）、左上角=区域分类、越界时变红
    · 右侧面板：填满率 score、命中的障碍列表、**所有深色轮廓面积前 6**
    · 三个滑块：obstacle_v_max / area_min / area_max —— 拖动即时生效

--------------------------------------------------------------------------
★怎么用它把门限定下来（2 分钟）
--------------------------------------------------------------------------
    1. 相机对着**灰车道**，确认 region=gray、命中 0 个
    2. 把一个**黑色圆柱**放进画面中央（模拟 30~60cm 远的障碍）
    3. 看右侧「深色轮廓面积」里那个明显的大值 A，以及「命中」是否 +1
       · 命中 0 而 A 很大  → area_max 太小，往右拖
       · 没放圆柱却有命中 → area_min 太小，往右拖
    4. 调好后点「复制参数」，把三个数发我，我写进正式配置

★骨架自身的两个已知 bug（本工具已绕开）
    1) `RegionClassifier()` 没有 __init__ → 只能空参构造
    2) `ObstacleFinder._dist_mm()` 把 cfg["cam_h"](480px) 当相机安装高度(mm)，
       distance_mm 是垃圾值 → 本工具**不显示也不使用**它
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
    import numpy as np
except ImportError:
    sys.exit("缺少 cv2/numpy：sudo apt install -y python3-opencv")

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
try:
    import vision_skeleton as VS
except ImportError as e:
    sys.exit("导入 vision_skeleton 失败（先 scp 到 %s）：%r" % (HERE, e))


# ===========================================================================
# 可实时调的门限
# ===========================================================================
TH = {
    "obstacle_v_max": float(VS.CFG.get("obstacle_v_max", 70)),
    "obstacle_area_min": float(VS.CFG.get("obstacle_area_min", 300)),
    "obstacle_area_max": float(VS.CFG.get("obstacle_area_max", 20000)),
}
LOCK = threading.Lock()
STATS = {"fps": 0.0, "region": "-", "oob": False, "score": {},
         "hits": [], "areas": [], "frames": 0, "cam": "-", "err": None}


def cfg_now():
    c = dict(VS.CFG)
    with LOCK:
        c.update(TH)
    return c


# ===========================================================================
# 相机
# ===========================================================================
class Cam:
    def __init__(self, idx, w=640, h=480):
        self.idx = idx
        self.cap = None
        self.name = "-"
        for how, cap in (("按编号", cv2.VideoCapture(idx, cv2.CAP_V4L2)),
                         ("按路径", cv2.VideoCapture("/dev/video%d" % idx, cv2.CAP_V4L2))):
            if cap is not None and cap.isOpened():
                self.cap = cap
                self.name = "/dev/video%d(%s)" % (idx, how)
                break
            if cap is not None:
                cap.release()
        if self.cap is None:
            STATS["err"] = "/dev/video%d 打不开" % idx
            return
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)
        self._f = None
        self._t = 0.0
        self._lk = threading.Lock()
        self._alive = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self._alive:
            ok, f = self.cap.read()
            if ok and f is not None:
                with self._lk:
                    self._f = f
                    self._t = time.time()
            else:
                time.sleep(0.01)

    def read(self):
        with self._lk:
            return (None if self._f is None else self._f.copy()), self._t

    def close(self):
        self._alive = False
        try:
            if self.cap is not None:
                self.cap.release()
        except Exception:                                      # noqa: BLE001
            pass


CAM = None


# ===========================================================================
# 分析 + 标注
# ===========================================================================
OBST = None
REGION = None


def dark_areas(frame, v_max, n=6):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    dark = cv2.inRange(hsv, np.array([0, 0, 0], np.uint8),
                       np.array([179, 255, int(v_max)], np.uint8))
    cnts, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    a = sorted((cv2.contourArea(c) for c in cnts), reverse=True)
    return [int(x) for x in a if x >= 20][:n]


def annotate(frame):
    """返回 (标注后的帧, stats)。stats 供 /api/state 用。"""
    global OBST, REGION
    if OBST is None:
        OBST = VS.ObstacleFinder(cfg_now())
    else:
        OBST.cfg = cfg_now()
    if REGION is None:
        REGION = VS.RegionClassifier()

    hits = OBST.find(frame)
    rg = REGION.classify(frame)
    with LOCK:
        vmax = TH["obstacle_v_max"]
    areas = dark_areas(frame, vmax)

    vis = frame.copy()
    h, w = vis.shape[:2]

    # 命中障碍
    #   ★骨架返回的 y_px 是**触地点**（boundingRect 的 y+h），也就是障碍与地面的
    #     接触点 —— 这个点才是后面算距离要用的。标注时按面积反推视半径，
    #     把圈画到障碍身上，看起来才直观；触地点单独打个十字。
    for ht in hits:
        x = int(ht["x_px"])
        yg = int(ht["y_px"])                       # 触地点
        r = int(max(8.0, (max(ht["area"], 1.0) / 3.14159) ** 0.5))
        cy = yg - r
        cv2.circle(vis, (x, cy), r + 3, (0, 255, 0), 2)
        cv2.drawMarker(vis, (x, yg), (0, 200, 255), cv2.MARKER_CROSS, 12, 1)
        cv2.putText(vis, "A=%d" % int(ht["area"]),
                    (x - r - 2, max(14, cy - r - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

    # 区域标签
    oob = bool(rg["out_of_lane"])
    col = (0, 0, 255) if oob else (0, 220, 0)
    lab = "%s%s" % (rg["region"].upper(), "   OUT-OF-LANE!" if oob else "")
    cv2.rectangle(vis, (0, 0), (w, 34), (0, 0, 0), -1)
    cv2.putText(vis, lab, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.65, col, 2)
    if oob:
        cv2.rectangle(vis, (2, 2), (w - 2, h - 2), (0, 0, 255), 4)

    # 底部区域填满率
    sc = rg["score"]
    txt = "gray%.2f yellow%.2f blue%.2f white%.2f" % (
        sc["gray"], sc["yellow"], sc["blue"], sc["white"])
    cv2.rectangle(vis, (0, h - 26), (w, h), (0, 0, 0), -1)
    cv2.putText(vis, txt, (8, h - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (200, 200, 200), 1)

    STATS.update(region=rg["region"], oob=oob, score=sc,
                 hits=[dict(x=int(t["x_px"]), y=int(t["y_px"]), area=int(t["area"]))
                       for t in hits],
                 areas=areas, cam=CAM.name if CAM else "-")
    return vis


# ===========================================================================
# 页面
# ===========================================================================
PAGE = r"""<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>避障实测 · 前视相机</title>
<style>
 :root{--bg:#11141a;--fg:#e8eaed;--mut:#8b94a3;--acc:#2ecc71;--bad:#e74c3c;--warn:#f39c12}
 *{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
 body{margin:0;background:var(--bg);color:var(--fg);
      font:15px/1.5 -apple-system,"Segoe UI","Microsoft YaHei",sans-serif}
 header{padding:8px 14px;background:#1a1f28;border-bottom:1px solid #2a3140;
        display:flex;gap:16px;align-items:center;flex-wrap:wrap}
 h1{font-size:16px;margin:0;font-weight:600}
 .tag{font-size:12px;color:var(--mut)}
 main{display:flex;gap:12px;padding:12px;flex-wrap:wrap}
 .left{flex:1 1 660px;min-width:320px}
 .right{flex:0 0 330px;min-width:300px}
 .card{background:#1a1f28;border:1px solid #2a3140;border-radius:10px;
       padding:11px;margin-bottom:11px}
 .card h2{font-size:13px;margin:0 0 8px;color:#c9d1d9;font-weight:600;
           text-transform:none;letter-spacing:0}
 #wrap{background:#000;border-radius:8px;overflow:hidden}
 #v{display:block;width:100%;height:auto}
 .kv{display:flex;justify-content:space-between;padding:4px 0;
     border-bottom:1px dashed #252c38;font-size:14px}
 .kv b{color:var(--acc)}
 .bad{color:var(--bad)!important}
 .warn{color:var(--warn)!important}
 .areas{font-family:ui-monospace,Consolas,monospace;font-size:13px;color:#c9d1d9;
        word-break:break-all}
 .sld{display:flex;align-items:center;gap:9px;margin:9px 0}
 .sld label{flex:0 0 116px;font-size:13px;color:var(--mut)}
 .sld input[type=range]{flex:1;height:34px}
 .sld span{flex:0 0 62px;text-align:right;font-weight:700;color:var(--acc);font-size:14px}
 button{background:#232a36;color:var(--fg);border:1px solid #333c4c;border-radius:8px;
        padding:10px;font-size:14px;min-height:44px;width:100%;cursor:pointer}
 button:hover{background:#2c3644}
 .hint{font-size:12.5px;color:var(--mut);margin-top:6px}
 ol{margin:6px 0 0 18px;padding:0;font-size:13px;color:var(--mut)}
</style></head><body>
<header>
  <h1>避障实测 · 前视相机</h1>
  <span class="tag" id="camtag">相机 —</span>
  <span class="tag" id="fpstag">fps —</span>
  <span class="tag" id="errtag"></span>
</header>
<main>
  <div class="left">
    <div class="card">
      <div id="wrap"><img id="v" src="/stream"></div>
      <div class="hint">绿圈 = 命中的障碍（A=面积）；左上角 = 区域分类；红框 = 越界告警</div>
    </div>
    <div class="card">
      <h2>所有深色轮廓面积（前 6）—— 用来定 area 门限</h2>
      <div class="areas" id="areas">—</div>
      <div class="hint">把黑柱放进画面，看哪个面积明显跳出来；那个数就是 A。</div>
    </div>
  </div>
  <div class="right">
    <div class="card">
      <h2>实时状态</h2>
      <div class="kv"><span>区域</span><b id="s_region">—</b></div>
      <div class="kv"><span>越界</span><b id="s_oob">—</b></div>
      <div class="kv"><span>命中障碍</span><b id="s_n">—</b></div>
      <div class="kv"><span>填满率</span><b id="s_score" style="font-size:12.5px">—</b></div>
    </div>

    <div class="card">
      <h2>门限（拖动即时生效）</h2>
      <div class="sld"><label>v_max</label>
        <input type="range" id="th_v" min="10" max="140" step="1">
        <span id="th_v_v">—</span></div>
      <div class="sld"><label>area_min</label>
        <input type="range" id="th_amin" min="0" max="6000" step="50">
        <span id="th_amin_v">—</span></div>
      <div class="sld"><label>area_max</label>
        <input type="range" id="th_amax" min="1000" max="80000" step="500">
        <span id="th_amax_v">—</span></div>
      <button onclick="copyTH()">复制参数</button>
      <div class="hint" id="th_msg"></div>
    </div>

    <div class="card">
      <h2>操作步骤</h2>
      <ol>
        <li>相机对着<b>灰车道</b> → 应 region=gray、命中 0</li>
        <li>放<b>黑柱</b>进画面 → 命中应 +1</li>
        <li>没放却命中 → area_min 往右拖</li>
        <li>放了不命中 → area_max 往右拖</li>
        <li>调好点「复制参数」发我</li>
      </ol>
    </div>
  </div>
</main>
<script>
const $=id=>document.getElementById(id);
let TH={};
async function post(u,d){
  const r=await fetch(u,{method:'POST',headers:{'Content-Type':'application/json'},
                         body:JSON.stringify(d||{})});
  return await r.json();
}
async function pull(){
  try{
    const j=await fetch('/api/state').then(r=>r.json());
    $('camtag').textContent='相机 '+(j.cam||'—');
    $('fpstag').textContent='fps '+(j.fps||'—');
    $('errtag').textContent=j.err?('!! '+j.err):'';
    $('s_region').textContent=j.region||'—';
    $('s_region').className = (j.region==='gray')?'':'warn';
    $('s_oob').textContent=j.oob?'是 ⚠':'否';
    $('s_oob').className=j.oob?'bad':'';
    $('s_n').textContent=(j.hits||[]).length;
    $('s_n').className=(j.hits||[]).length?'':'';
    const sc=j.score||{};
    $('s_score').textContent='g'+(sc.gray??0).toFixed(2)+' y'+(sc.yellow??0).toFixed(2)
        +' b'+(sc.blue??0).toFixed(2)+' w'+(sc.white??0).toFixed(2);
    $('areas').textContent=(j.areas&&j.areas.length)?j.areas.join('   '):'（无深色块）';
    if(!TH.locked && j.th){ TH=j.th; sync(); TH.locked=true; }
  }catch(e){}
}
function sync(){
  $('th_v').value=TH.obstacle_v_max;   $('th_v_v').textContent=TH.obstacle_v_max;
  $('th_amin').value=TH.obstacle_area_min;
  $('th_amin_v').textContent=TH.obstacle_area_min;
  $('th_amax').value=TH.obstacle_area_max;
  $('th_amax_v').textContent=TH.obstacle_area_max;
}
async function push(){
  TH.obstacle_v_max=+$('th_v').value;
  TH.obstacle_area_min=+$('th_amin').value;
  TH.obstacle_area_max=+$('th_amax').value;
  $('th_v_v').textContent=TH.obstacle_v_max;
  $('th_amin_v').textContent=TH.obstacle_area_min;
  $('th_amax_v').textContent=TH.obstacle_area_max;
  await post('/api/th',TH);
}
['th_v','th_amin','th_amax'].forEach(id=>
  $(id).addEventListener('input',()=>{ push(); }));
async function copyTH(){
  const t='obstacle_v_max=%d obstacle_area_min=%d obstacle_area_max=%d'
      .replace('%d',TH.obstacle_v_max).replace('%d',TH.obstacle_area_min)
      .replace('%d',TH.obstacle_area_max);
  try{ await navigator.clipboard.writeText(t); $('th_msg').textContent='已复制: '+t; }
  catch(e){ $('th_msg').textContent=t; }
}
setInterval(pull,800); pull();
</script></body></html>"""


# ===========================================================================
# HTTP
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

    def do_GET(self):
        p = self.path.split("?")[0]
        if p == "/":
            return self._send(200, PAGE)
        if p == "/api/state":
            with LOCK:
                d = dict(STATS)
                d["th"] = dict(TH)
            return self._send(200, json.dumps(d, ensure_ascii=False),
                              "application/json; charset=utf-8")
        if p == "/stream":
            return self._stream()
        return self._send(404, "not found")

    def _stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        t_prev = time.time()
        cnt = 0
        fps = 0.0
        try:
            while True:
                if CAM is None or CAM.cap is None:
                    time.sleep(0.2)
                    continue
                fr, _ = CAM.read()
                if fr is None:
                    time.sleep(0.01)
                    continue
                vis = annotate(fr)
                ok, buf = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 78])
                if not ok:
                    continue
                b = buf.tobytes()
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                self.wfile.write(("Content-Length: %d\r\n\r\n" % len(b)).encode())
                self.wfile.write(b)
                self.wfile.write(b"\r\n")
                cnt += 1
                now = time.time()
                if now - t_prev >= 1.0:
                    fps = cnt / (now - t_prev)
                    cnt, t_prev = 0, now
                with LOCK:
                    STATS["fps"] = round(fps, 1)
                    STATS["frames"] += 1
        except Exception:                                  # noqa: BLE001
            pass

    def do_POST(self):
        p = self.path.split("?")[0]
        n = int(self.headers.get("Content-Length") or 0)
        try:
            b = json.loads(self.rfile.read(n) or b"{}")
        except Exception:                                  # noqa: BLE001
            b = {}
        if p == "/api/th":
            with LOCK:
                for k in TH:
                    if k in b:
                        try:
                            TH[k] = float(b[k])
                        except Exception:                  # noqa: BLE001
                            pass
            return self._send(200, json.dumps(dict(ok=True, th=TH),
                                              ensure_ascii=False),
                              "application/json; charset=utf-8")
        return self._send(404, "not found")


# ===========================================================================
# 终端文字模式
# ===========================================================================
def text_mode(idx, sec):
    cap_cam = Cam(idx)
    if cap_cam.cap is None:
        print("!! /dev/video%d 打不开（先 pkill -f monitor_ui）" % idx)
        return 2
    print("[cam] %s 已打开" % cap_cam.name)
    t0 = last = time.time()
    try:
        while True:
            fr, _ = cap_cam.read()
            if fr is None:
                time.sleep(0.02)
                continue
            now = time.time()
            if sec and now - t0 >= sec:
                break
            if now - last >= 0.5:
                last = now
                vis = annotate(fr)
                st = dict(STATS)
                print("t=%5.1fs region=%-7s oob=%-5s hits=%d areas=%s"
                      % (now - t0, st["region"], st["oob"],
                         len(st["hits"]), st["areas"]))
            time.sleep(0.005)
    except KeyboardInterrupt:
        print("\nbye")
    finally:
        cap_cam.close()
    return 0


# ===========================================================================
def main():
    global CAM
    ap = argparse.ArgumentParser(description="前视相机避障实测（Web 实时画面）")
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--port", type=int, default=8094)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--text", action="store_true", help="终端文字模式")
    ap.add_argument("--sec", type=float, default=0.0, help="文字模式跑多少秒")
    ap.add_argument("--no-cam", action="store_true", help="不开相机（只测网页）")
    a = ap.parse_args()
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:                                      # noqa: BLE001
        pass

    print("=" * 72)
    print(" 前视相机 · 避障实测")
    print("=" * 72)
    print(" ★先执行： pkill -f monitor_ui ; pkill -f calib_ui ; sleep 1")
    print()

    if a.text:
        return text_mode(a.cam, a.sec)

    if a.no_cam:
        CAM = type("X", (), dict(cap=None, name="--no-cam",
                                 read=lambda s: (None, 0),
                                 close=lambda s: None))()
    else:
        CAM = Cam(a.cam)

    srv = ThreadingHTTPServer((a.host, a.port), H)
    print(" 打开浏览器：")
    print("   RDK 的 HDMI 屏 : http://127.0.0.1:%d/" % a.port)
    print("   笔记本         : http://<板子IP>:%d/" % a.port)
    print()
    print(" 页面上有 3 个滑块可以实时调门限；调好点『复制参数』发我。")
    print(" Ctrl+C 退出")
    print("=" * 72)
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

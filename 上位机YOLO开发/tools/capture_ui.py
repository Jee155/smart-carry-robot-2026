#!/usr/bin/env python3
"""capture_ui.py — 数据采集台 · **板上浏览器版**（跑在 RDK X5 上）

相机插在板上时用这个；相机插在笔记本上时用 ``capture_desktop.py``（PyQt6 桌面版）。
两者共用 ``capture_core.py`` 的矩阵 / 命名 / 进度 / 检测 / 画质逻辑。

用法（在板上）
--------------
::

    python3 -u capture_ui.py --outdir /root/capture_data --exposure 100

浏览器打开 ``http://<板子IP>:8093/``。启停建议用 ``capture_ctl.sh``：::

    bash capture_ctl.sh status | stop | start | restart | log | fg

快捷键：空格=拍摄　B=连拍　N=下一组　P=上一组　S=跳过本组　Enter=标记完成
        D=删除上一张　R=重拍上一张　C=锁定曝光　1~7=按距离档跳转
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import urlparse

import cv2
import numpy as np
from capture_core import (
    DEFAULT_BASE_DEG,
    DEFAULT_F_PX,
    DEFAULT_HEIGHT,
    DEFAULT_OUTDIR,
    DEFAULT_PORT,
    DEFAULT_WIDTH,
    Camera,
    Session,
    build_matrix,
    detect_cylinder,
    draw_overlay,
    quality_metrics,
)

# ==============================================================================
# 应用状态
# ==============================================================================


class App:
    """把相机、会话、矩阵、最新帧与统计串起来。"""

    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.matrix = build_matrix()
        self.camera = Camera(str(args.device), args.width, args.height, args.buffersize)
        self.session = Session(Path(args.outdir), self.matrix)
        self.lock = threading.Lock()
        self.raw_frame: np.ndarray | None = None
        self.frame_seq = 0
        self.metrics: dict[str, Any] = {}
        self.detection: dict[str, Any] | None = None
        self.last_error = ""
        self.overlay = {"detect": True, "lines": True, "quality": True}
        self.burst = 3
        self.f_px = args.f_px
        # 降频：黑柱检测与画质分析都很贵，每帧都算会让预览掉到 ~10fps
        self.detect_every = max(1, int(args.detect_every))
        self.quality_every = max(1, int(args.quality_every))
        self.stream_width = int(args.stream_width)
        self.work_width = int(args.work_width)
        self.session.state.base_deg = int(args.base_deg)
        self.running = True
        self.worker = threading.Thread(target=self._loop, daemon=True)
        self.worker.start()

    # ---- 主循环 ----
    def _loop(self) -> None:
        """采集线程：取帧 →（降频）画质与检测 → 发布原始帧（叠加交给推流线程）。"""
        tick = 0
        while self.running:
            frame = self.camera.read()
            if frame is None:
                time.sleep(0.05)
                continue
            tick += 1
            if self.overlay["detect"] and tick % self.detect_every == 0:
                detection = detect_cylinder(frame, self.work_width)
            else:
                detection = self.detection
            metrics = quality_metrics(frame) if tick % self.quality_every == 0 else self.metrics
            with self.lock:
                self.raw_frame = frame
                self.frame_seq += 1
                self.metrics = metrics
                self.detection = detection

    def render(
        self, frame: np.ndarray, detection: dict[str, Any] | None, metrics: dict[str, Any]
    ) -> np.ndarray:
        """给推流用的画面：叠加辅助信息 + 缩到 stream_width（省 JPEG 编码时间）。"""
        view = draw_overlay(
            frame,
            detection,
            metrics,
            f_px=self.f_px,
            lines=bool(self.overlay["lines"]),
            quality_text=bool(self.overlay["quality"]),
        )
        if self.stream_width > 0 and view.shape[1] > self.stream_width:
            scale = self.stream_width / float(view.shape[1])
            view = cv2.resize(view, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        return view

    def snapshot(self) -> np.ndarray | None:
        """取当前原始帧（不带叠加），用于拍照。"""
        return self.camera.read()

    # ---- 组导航 ----
    def goto(self, index: int) -> dict[str, Any]:
        """跳到指定组（越界则夹紧）。"""
        self.session.state.current = max(0, min(index, len(self.matrix) - 1))
        self.session.save()
        return self.status()

    def move(self, delta: int) -> dict[str, Any]:
        """上一组 / 下一组。"""
        return self.goto(self.session.state.current + delta)

    def next_pending(self) -> dict[str, Any]:
        """自动跳到下一个未完成的组。"""
        total = len(self.matrix)
        for offset in range(total):
            index = (self.session.state.current + offset) % total
            group = self.matrix[index]
            item = self.session.state.group_state(group.gid, group.target_shots)
            if item["state"] == "pending":
                return self.goto(index)
        return self.status()

    def mark(self, state: str) -> dict[str, Any]:
        """标记当前组（done / skipped / pending）。"""
        group = self.matrix[self.session.state.current]
        self.session.state.group_state(group.gid, group.target_shots)["state"] = state
        self.session.save()
        return self.status()

    def reset_group(self) -> dict[str, Any]:
        """把当前组的已拍计数清零（不删文件，仅重置计数）。"""
        group = self.matrix[self.session.state.current]
        item = self.session.state.group_state(group.gid, group.target_shots)
        item["done"] = 0
        item["state"] = "pending"
        self.session.save()
        return self.status()

    def set_base_deg(self, value: int) -> dict[str, Any]:
        """记录当前 base 轴角度（侧装相机朝前用的那个角度，写进 meta.csv）。"""
        self.session.state.base_deg = int(value)
        self.session.save()
        return self.status()

    # ---- 状态 ----
    def status(self) -> dict[str, Any]:
        """给前端的完整状态。"""
        with self.lock:
            metrics = dict(self.metrics)
            detection = dict(self.detection) if self.detection else None
            seq = self.frame_seq
        index = self.session.state.current
        group = self.matrix[index]
        item = self.session.state.group_state(group.gid, group.target_shots)
        return {
            "camera": self.camera.info(),
            "metrics": metrics,
            "detection": detection,
            "detected_dist": "%.0fmm" % (self.f_px * 100.0 / detection["h"]) if detection else "",
            "f_px": self.f_px,
            "index": index,
            "total": len(self.matrix),
            "group": {
                "gid": group.gid,
                "zone": group.zone,
                "label": group.label(),
                "place": group.place_hint,
                "car": group.car_hint,
                "light": group.light_hint,
                "target": item["target"],
                "done": item["done"],
                "state": item["state"],
                "filename_next": self.session.filename(group),
            },
            "summary": self.session.state.summary(self.matrix),
            "burst": self.burst,
            "session": {
                "name": self.session.state.name,
                "dir": str(self.session.dir),
                "created": self.session.state.created,
                "operator": self.session.state.operator,
                "site": self.session.state.site,
                "exposure": self.session.state.exposure,
                "base_deg": self.session.state.base_deg,
            },
            "files": self.session.state.files[-24:],
            "seq": seq,
            "error": self.last_error,
        }

    # ---- 拍摄 ----
    def shoot(self, count: int, note: str = "") -> dict[str, Any]:
        """连拍 count 张（每张重新取帧）。"""
        group = self.matrix[self.session.state.current]
        saved: list[str] = []
        for _ in range(max(1, count)):
            frame = self.snapshot()
            if frame is None:
                return {"ok": False, "error": "取帧失败（相机占用或掉线）", "saved": saved}
            result = self.session.shoot(frame, group, self.session.state.exposure, note)
            if not result.get("ok"):
                return result
            saved.append(str(result["file"]))
            time.sleep(0.12)
        return {"ok": True, "saved": saved}

    def reshoot_last(self, note: str = "reshoot") -> dict[str, Any]:
        """重拍上一张：删掉最后一张并就地补拍一张（同一组、文件名不变）。"""
        files = self.session.state.files
        if not files:
            return {"ok": False, "error": "还没有可重拍的照片"}
        last = files[-1]
        gid = str(last["gid"])
        self.session.delete([str(last["filename"])])
        index = next(
            (i for i, group in enumerate(self.matrix) if group.gid == gid),
            self.session.state.current,
        )
        self.session.state.current = index
        self.session.save()
        return self.shoot(1, note)

    def stop(self) -> None:
        """收尾。"""
        self.running = False
        self.camera.close()


# ==============================================================================
# 页面
# ==============================================================================

PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<title>数据采集台</title>
<style>
 *{box-sizing:border-box}
 body{margin:0;background:#11151c;color:#e6edf3;font:14px/1.5 "Segoe UI",system-ui,sans-serif}
 #wrap{display:flex;height:100vh}
 #left{flex:1;display:flex;flex-direction:column;padding:8px;min-width:0}
 #stream{width:100%;background:#000;border-radius:6px;object-fit:contain}
 #bar{display:flex;gap:8px;flex-wrap:wrap;margin-top:8px}
 #right{width:430px;overflow:auto;padding:10px;background:#161b22;border-left:1px solid #2a323d}
 h3{margin:14px 0 6px;font-size:13px;color:#8b98a5;text-transform:uppercase;letter-spacing:.06em}
 .card{background:#1c232c;border:1px solid #2a323d;border-radius:8px;padding:10px;margin-bottom:10px}
 .next{border-color:#3fb950}
 .big{font-size:16px;font-weight:600;color:#7ee787}
 .hint{color:#c9d1d9;margin:4px 0}
 .hint b{color:#79c0ff}
 button{background:#21262d;color:#e6edf3;border:1px solid #30363d;border-radius:6px;padding:7px 11px;cursor:pointer;font-size:13px}
 button:hover{background:#30363d}
 button.primary{background:#238636;border-color:#2ea043;font-weight:600}
 button.warn{background:#8b1f1f;border-color:#b03a3a}
 button.ghost{background:transparent}
 button:disabled{opacity:.45;cursor:not-allowed}
 .row{display:flex;gap:6px;flex-wrap:wrap;align-items:center;margin:6px 0}
 label{display:block;font-size:12px;color:#8b98a5;margin-top:6px}
 input,select{width:100%;background:#0d1117;color:#e6edf3;border:1px solid #30363d;border-radius:5px;padding:5px}
 input[type=range]{padding:0}
 table{width:100%;border-collapse:collapse;font-size:12px}
 td,th{padding:3px 4px;border-bottom:1px solid #21262d;text-align:left}
 .pill{display:inline-block;padding:1px 7px;border-radius:10px;font-size:11px}
 .pending{background:#3d2f00;color:#e3b341}
 .done{background:#0f3d1a;color:#7ee787}
 .skipped{background:#3a3a3a;color:#adbac7}
 #thumbs{display:grid;grid-template-columns:repeat(4,1fr);gap:5px;max-height:230px;overflow:auto}
 #thumbs img{width:100%;border-radius:4px;border:1px solid #30363d;cursor:pointer}
 .kv{display:flex;justify-content:space-between;font-size:12.5px;padding:2px 0}
 .ok{color:#7ee787}.bad{color:#ff7b72}
</style></head><body><div id="wrap">
<div id="left">
  <img id="stream" src="/stream" alt="stream">
  <div id="bar">
    <button class="primary" onclick="shoot(1)">拍摄 (空格)</button>
    <button onclick="shoot(burst)">连拍 <span id="bN">3</span> 张 (B)</button>
    <button onclick="reshootLast()">重拍上一张 (R)</button>
    <button onclick="delLast()">删除上一张 (D)</button>
    <button class="ghost" onclick="toggleFull()">全屏</button>
  </div>
  <div id="bar">
    <label style="margin:0">叠加：</label>
    <button class="ghost" onclick="setOverlay('detect')">黑柱框</button>
    <button class="ghost" onclick="setOverlay('lines')">辅助线</button>
    <button class="ghost" onclick="setOverlay('quality')">画质文字</button>
    <span id="ovState" style="color:#8b98a5"></span>
  </div>
</div>

<div id="right">
  <div class="card next">
    <div style="color:#8b98a5;font-size:12px">下一组（第 <span id="idx">1</span> / <span id="tot">1</span> 组）
      <span id="gstate" class="pill pending">待拍</span></div>
    <div class="big" id="glabel">…</div>
    <div class="hint"><b>【摆圆柱】</b><span id="gplace"></span></div>
    <div class="hint"><b>【摆车】</b><span id="gcar"></span></div>
    <div class="hint"><b>【光照】</b><span id="glight"></span></div>
    <div class="hint" style="color:#8b98a5">本组 <span id="gdone">0</span>/<span id="gtarget">3</span> 张 ｜ 下一张文件名：<code id="gfile">-</code></div>
    <div class="row">
      <button class="ghost" onclick="nav(-1)">上一组 (P)</button>
      <button class="ghost" onclick="nav(1)">下一组 (N)</button>
      <button onclick="nextPending()">跳到下一个待拍</button>
      <button class="primary" onclick="mark('done')">标记完成</button>
      <button onclick="mark('skipped')">跳过本组 (S)</button>
      <button class="ghost" onclick="resetGroup()">重置本组计数</button>
    </div>
    <div class="row">
      <label style="margin:0">跳转到</label>
      <input id="jump" type="number" min="1" style="width:80px" placeholder="组号">
      <button class="ghost" onclick="jumpTo()">跳转</button>
      <input id="jumpd" type="number" style="width:80px" placeholder="mm">
      <button class="ghost" onclick="jumpDist()">按距离跳</button>
    </div>
    <div class="row">
      <label style="margin:0">base 角度(°)</label>
      <input id="base" type="number" value="180" style="width:80px" onchange="setBase(this.value)">
      <span style="color:#8b98a5;font-size:12px">侧装相机朝前的角度，会写进 meta.csv 的 base_deg 列</span>
    </div>
  </div>

  <div class="card">
    <h3 style="margin-top:0">拍摄</h3>
    <div class="row">
      <label style="margin:0">本组连拍张数</label>
      <input id="burstIn" type="number" min="1" max="20" value="3" style="width:70px" onchange="setBurst(this.value)">
      <button class="primary" onclick="shoot(1)">拍 1 张</button>
      <button class="primary" onclick="shoot(burst)">连拍</button>
    </div>
    <div class="row">
      <input id="note" placeholder="备注（写进 meta.csv）">
    </div>
    <div id="msg" style="min-height:18px;color:#7ee787"></div>
  </div>

  <div class="card">
    <h3 style="margin-top:0">相机</h3>
    <div class="kv"><span>实际分辨率 / 格式</span><b id="cres">-</b></div>
    <div class="kv"><span>取流帧率</span><b id="cfps">-</b></div>
    <div class="kv"><span>后端 / BUFFERSIZE</span><b id="cbuf">-</b></div>
    <label>曝光 exposure（越小越暗）</label>
    <div class="row"><input id="exp" type="range" min="1" max="2000" style="flex:1" oninput="expV(this.value)">
      <input id="expN" type="number" style="width:80px" onchange="expV(this.value)"></div>
    <label>增益 gain</label>
    <div class="row"><input id="gain" type="range" min="0" max="100" style="flex:1" oninput="gainV(this.value)">
      <input id="gainN" type="number" style="width:80px" onchange="gainV(this.value)"></div>
    <label>亮度 / 对比度</label>
    <div class="row">
      <input id="bri" type="range" min="-64" max="64" style="flex:1" oninput="ctlV('brightness',this.value)">
      <input id="con" type="range" min="0" max="64" style="flex:1" oninput="ctlV('contrast',this.value)">
    </div>
    <div class="row">
      <button class="primary" onclick="lockExp()">一键锁定曝光 (C)</button>
      <button onclick="unlockExp()">恢复自动曝光</button>
      <button class="ghost" onclick="reopenCam()">重开相机</button>
    </div>
    <label>白平衡色温（K；先关自动白平衡再设，画面偏绿就往低调）</label>
    <div class="row">
      <input id="wbt" type="range" min="2800" max="6500" step="50" style="flex:1" oninput="wbTempV(this.value)">
      <input id="wbtN" type="number" min="2800" max="6500" style="width:90px" onchange="wbTempV(this.value)">
    </div>
    <div class="row">
      <button class="ghost" onclick="wbAuto()">白平衡自动</button>
      <button class="ghost" onclick="wbLock()">锁定白平衡</button>
      <button class="ghost" onclick="defaults()">恢复默认</button>
    </div>
  </div>

  <div class="card">
    <h3 style="margin-top:0">画面诊断</h3>
    <div class="kv"><span>亮度均值</span><b id="qmean">-</b></div>
    <div class="kv"><span>过曝像素占比</span><b id="qover">-</b></div>
    <div class="kv"><span>清晰度（拉普拉斯方差）</span><b id="qsharp">-</b></div>
    <div class="kv"><span>判定</span><b id="qverdict">-</b></div>
    <div class="kv"><span>黑柱像素高度</span><b id="dh">未检出</b></div>
    <div class="kv"><span>估算距离（粗估 f_px=<span id="dfpx">-</span>）</span><b id="ddist">-</b></div>
  </div>

  <div class="card">
    <h3 style="margin-top:0">进度</h3>
    <div class="kv"><span>会话</span><b id="ssname">-</b></div>
    <div class="kv"><span>组</span><b id="sgroups">-</b></div>
    <div class="kv"><span>张数</span><b id="sshots">-</b></div>
    <div class="row">
      <button class="primary" onclick="download()">打包下载 zip</button>
      <button class="ghost" onclick="window.open('/meta.csv','_blank')">看 meta.csv</button>
      <button class="ghost" onclick="location.reload()">刷新页面</button>
    </div>
    <div class="row">
      <input id="sname" placeholder="新会话名（留空=时间戳）">
      <input id="ssite" placeholder="场地">
      <button class="warn" onclick="newSession()">新建会话</button>
    </div>
  </div>

  <div class="card">
    <h3 style="margin-top:0">上一张（回看 / 重拍）</h3>
    <img id="lastImg" style="width:100%;border-radius:6px;border:1px solid #30363d;cursor:pointer;display:none" alt="上一张" onclick="openLast()">
    <div class="kv"><span id="lastName" style="color:#8b98a5;font-size:12px">还没有照片</span></div>
    <div class="row">
      <button class="primary" onclick="reshootLast()">重拍这一张 (R)</button>
      <button onclick="delLast()">删除这一张 (D)</button>
      <button class="ghost" onclick="openLast()">看原图</button>
    </div>
  </div>

  <div class="card">
    <h3 style="margin-top:0">本次已拍（点开大图，右键可存）</h3>
    <div id="thumbs"></div>
    <div class="row" style="margin-top:8px">
      <button class="ghost" onclick="clearThumbs()">清空缩略图显示</button>
      <span style="color:#8b98a5;font-size:12px">删除用上面的按钮或下面的列表</span>
    </div>
    <table id="fileTable"><tbody></tbody></table>
  </div>
</div></div>

<script>
let burst=3, files=[], overlay={detect:1,lines:1,quality:1};
async function api(path,body){
  const opt = body ? {method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)} : {};
  const r = await fetch(path,opt); return r.json();
}
function msg(t,bad){const m=document.getElementById('msg');m.textContent=t;m.style.color=bad?'#ff7b72':'#7ee787';}
async function refresh(){
  const s = await api('/state');
  document.getElementById('idx').textContent = s.index+1;
  document.getElementById('tot').textContent = s.total;
  document.getElementById('glabel').textContent = s.group.label;
  document.getElementById('gplace').textContent = s.group.place;
  document.getElementById('gcar').textContent = s.group.car;
  document.getElementById('glight').textContent = s.group.light;
  document.getElementById('gdone').textContent = s.group.done;
  document.getElementById('gtarget').textContent = s.group.target;
  document.getElementById('gfile').textContent = s.group.filename_next;
  const st = document.getElementById('gstate');
  st.textContent = {pending:'待拍',done:'已完成',skipped:'已跳过'}[s.group.state]||s.group.state;
  st.className = 'pill ' + s.group.state;
  document.getElementById('base').value = s.session.base_deg;
  document.getElementById('cres').textContent = s.camera.open ? (s.camera.width+'×'+s.camera.height+' '+s.camera.fourcc) : '未打开';
  document.getElementById('cfps').textContent = s.camera.fps ?? '-';
  document.getElementById('cbuf').textContent = (s.camera.backend||'-') + ' / ' + (s.camera.buffersize ?? '-');
  document.getElementById('qmean').textContent = s.metrics.mean ?? '-';
  document.getElementById('qover').textContent = ((s.metrics.over_ratio??0)*100).toFixed(1)+'%';
  document.getElementById('qsharp').textContent = s.metrics.sharpness ?? '-';
  const v = document.getElementById('qverdict');
  v.textContent = s.metrics.verdict_cn ?? '-';
  v.className = (s.metrics.verdict==='ok')?'ok':'bad';
  document.getElementById('dh').textContent = s.detection ? (s.detection.h+' px') : '未检出';
  document.getElementById('ddist').textContent = s.detected_dist || '-';
  document.getElementById('dfpx').textContent = s.f_px;
  document.getElementById('ssname').textContent = s.session.name;
  const su = s.summary;
  document.getElementById('sgroups').textContent = su.groups_done+'/'+su.groups_total+'（跳过 '+su.groups_skipped+'，待拍 '+su.groups_pending+'）';
  document.getElementById('sshots').textContent = su.shots+'/'+su.shots_target;
  document.getElementById('burstIn').value = s.burst; document.getElementById('bN').textContent = s.burst;
  document.getElementById('ovState').textContent = JSON.stringify(overlay);
  if (s.camera.open){ document.getElementById('expN').value = s.camera.exposure; document.getElementById('exp').value = s.camera.exposure; }
  files = s.files||[];
  const tb = document.querySelector('#fileTable tbody');
  tb.innerHTML = files.slice().reverse().map(f=>'<tr><td>'+f.filename+'</td><td>'+f.gid+'</td><td><button class="ghost" data-del="'+f.filename+'">删</button></td></tr>').join('');
  if (s.error) msg(s.error,true);
}
async function shoot(n){
  msg('拍摄中…');
  const s = await api('/shoot',{count:n, note:document.getElementById('note').value});
  if (s.ok){ msg('已保存 '+s.saved.length+' 张：'+s.saved.join(', ')); document.getElementById('note').value=''; }
  else msg('失败：'+(s.error||'?'),true);
  refresh();
}
async function nav(d){ await api('/nav',{delta:d}); refresh(); }
async function nextPending(){ await api('/next_pending',{}); refresh(); }
async function mark(state){ await api('/mark',{state:state}); refresh(); }
async function resetGroup(){ if(confirm('把本组计数清零？（不会删除已拍文件）')){ await api('/reset_group',{}); refresh(); } }
async function jumpTo(){ const v=parseInt(document.getElementById('jump').value||'0',10); if(v>0){ await api('/goto',{index:v-1}); refresh(); } }
async function jumpDist(){ const mm=parseInt(document.getElementById('jumpd').value||'0',10); if(mm>0){ const r=await api('/goto_distance',{mm:mm}); msg(r.found?('已跳到 '+mm+'mm 的组'):'没有该距离档的组', !r.found); refresh(); } }
async function delLast(){ await api('/delete_last',{}); msg('已删除上一张'); refresh(); }
let lastFile='';
async function reshootLast(){ const r=await api('/reshoot',{note:'reshoot'}); msg(r.ok?('已重拍：'+(r.saved||[]).join(', ')):('重拍失败：'+(r.error||'?')), !r.ok); refresh(); }
function openLast(){ if(lastFile) window.open('/image/'+lastFile,'_blank'); }
async function wbTempV(v){ document.getElementById('wbtN').value=v; document.getElementById('wbt').value=v; await api('/wb_temperature',{value:parseFloat(v)}); msg('白平衡色温已设 '+v+' K'); }
async function delOne(name){ if(confirm('删除 '+name+' ?')){ await api('/delete',{files:[name]}); refresh(); } }
async function setBase(v){ await api('/base_deg',{value:parseFloat(v)}); msg('base 角度已记为 '+v+'°，会写进 meta.csv'); }
function setBurst(v){ burst=Math.max(1,parseInt(v||'3',10)); document.getElementById('bN').textContent=burst; api('/burst',{count:burst}); }
async function setOverlay(k){ overlay[k]=overlay[k]?0:1; await api('/overlay',overlay); }
async function expV(v){ document.getElementById('exp').value=v; document.getElementById('expN').value=v; await api('/camera',{name:'exposure',value:parseFloat(v)}); }
async function gainV(v){ document.getElementById('gain').value=v; document.getElementById('gainN').value=v; await api('/camera',{name:'gain',value:parseFloat(v)}); }
async function ctlV(n,v){ await api('/camera',{name:n,value:parseFloat(v)}); }
async function lockExp(){ const e=parseFloat(document.getElementById('expN').value||'100'); await api('/lock_exposure',{exposure:e,gain:parseFloat(document.getElementById('gainN').value||'0')}); msg('已锁定曝光 '+e); refresh(); }
async function unlockExp(){ await api('/unlock_exposure',{}); msg('已恢复自动曝光（采集时不要用）',true); }
async function wbAuto(){ await api('/camera',{name:'auto_wb',value:1}); }
async function wbLock(){ await api('/camera',{name:'auto_wb',value:0}); }
async function defaults(){ await api('/defaults',{}); }
async function reopenCam(){ await api('/reopen',{}); msg('已重开相机'); refresh(); }
function download(){ location.href='/download'; }
async function newSession(){
  const name=document.getElementById('sname').value, site=document.getElementById('ssite').value;
  if(!confirm('新建会话会切换到新目录（旧会话保留）')) return;
  await api('/new_session',{name:name,site:site}); msg('已新建会话'); refresh();
}
function clearThumbs(){ document.getElementById('thumbs').innerHTML=''; }
function toggleFull(){ const el=document.getElementById('stream'); if(!document.fullscreenElement) el.requestFullscreen(); else document.exitFullscreen(); }

function renderThumbs(list){
  const box=document.getElementById('thumbs');
  list.slice(-24).reverse().forEach(f=>{
    if(box.querySelector('[data-n="'+f.filename+'"]')) return;
    const img=document.createElement('img');
    img.src='/thumb/'+f.filename; img.dataset.n=f.filename;
    img.title=f.filename+' | 点击放大'; img.onclick=()=>window.open('/image/'+f.filename,'_blank');
    box.prepend(img);
  });
}
const _orig = refresh;
refresh = async function(){
  await _orig(); renderThumbs(files);
  const img=document.getElementById('lastImg'), name=document.getElementById('lastName');
  if(files.length){
    const f=files[files.length-1]; lastFile=f.filename;
    img.src='/thumb/'+f.filename; img.style.display='block';
    name.textContent=f.filename+' ｜ '+f.gid+' ｜ base '+f.base_deg+'° ｜ '+f.shot_time;
  } else { img.style.display='none'; name.textContent='还没有照片'; }
};

document.addEventListener('keydown',e=>{
  if(['INPUT','SELECT','TEXTAREA'].includes(e.target.tagName)) return;
  const k=e.key.toLowerCase();
  if(e.code==='Space'){ e.preventDefault(); shoot(1); }
  else if(k==='b') shoot(burst);
  else if(k==='n') nav(1);
  else if(k==='p') nav(-1);
  else if(k==='s') mark('skipped');
  else if(k==='d') delLast();
  else if(k==='r') reshootLast();
  else if(k==='c') lockExp();
  else if(k==='enter'){ e.preventDefault(); mark('done'); }
  else if('1234567'.includes(k)){ const mm=[250,400,600,800,1000,1300,1500][parseInt(k,10)-1]; api('/goto_distance',{mm:mm}).then(refresh); }
});
// 列表里的「删」按钮用事件委托（避免把文件名拼进 onclick 造成转义地狱）
document.addEventListener('click', e => {
  const target = e.target;
  const name = target && target.getAttribute ? target.getAttribute('data-del') : null;
  if(name) delOne(name);
});
setInterval(refresh,1000); refresh();
</script></body></html>
"""


# ==============================================================================
# HTTP 服务
# ==============================================================================


class Handler(BaseHTTPRequestHandler):
    """HTTP 路由。"""

    app: App  # 由 main() 注入

    def log_message(self, fmt: str, *args: Any) -> None:
        """静音默认访问日志（板上别刷屏）。"""
        return

    # ---- 工具 ----
    def _json(self, payload: Any, code: int = 200) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _bytes(self, body: bytes, ctype: str, code: int = 200, filename: str = "") -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        if filename:
            self.send_header("Content-Disposition", 'attachment; filename="%s"' % filename)
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self) -> dict[str, Any]:
        length = int(self.headers.get("Content-Length") or 0)
        if length <= 0:
            return {}
        try:
            return json.loads(self.rfile.read(length).decode("utf-8"))
        except Exception:
            return {}

    def _jpg(self, frame: np.ndarray, quality: int = 85) -> bytes:
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
        return buf.tobytes() if ok else b""

    # ---- GET ----
    def do_GET(self) -> None:
        path = urlparse(self.path).path
        app = Handler.app
        if path in ("/", "/index.html"):
            self._bytes(PAGE.encode("utf-8"), "text/html; charset=utf-8")
        elif path == "/state":
            self._json(app.status())
        elif path == "/stream":
            self.stream()
        elif path == "/meta.csv":
            data = app.session.meta_path.read_bytes() if app.session.meta_path.exists() else b""
            self._bytes(data, "text/csv; charset=utf-8")
        elif path == "/download":
            out = app.session.zip_bytes()
            self._bytes(out.read_bytes(), "application/zip", filename=out.name)
        elif path.startswith("/thumb/"):
            self.send_image(app.session.thumbs / Path(path).name, thumb=True)
        elif path.startswith("/image/"):
            self.send_image(app.session.dir / Path(path).name, thumb=False)
        elif path == "/favicon.ico":
            self._bytes(b"", "image/x-icon")
        else:
            self._json({"error": "not found", "path": path}, 404)

    def send_image(self, path: Path, thumb: bool) -> None:
        """发送缩略图或原图（缩略图不在就现场生成）。"""
        app = Handler.app
        if not path.exists() and thumb:
            original = app.session.dir / path.name
            if original.exists():
                frame = cv2.imread(str(original))
                if frame is not None:
                    app.session.make_thumb(path.name, frame)
        if not path.exists():
            self._json({"error": "no such image"}, 404)
            return
        self._bytes(path.read_bytes(), "image/jpeg")

    def stream(self) -> None:
        """MJPEG 推流。"""
        app = Handler.app
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        last = -1
        try:
            while True:
                with app.lock:
                    raw = app.raw_frame
                    seq = app.frame_seq
                    detection = app.detection
                    metrics = app.metrics
                if raw is None:
                    time.sleep(0.05)
                    continue
                if seq == last:
                    time.sleep(0.02)
                    continue
                last = seq
                payload = self._jpg(app.render(raw, detection, metrics), 80)
                if not payload:
                    continue
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ")
                self.wfile.write(str(len(payload)).encode())
                self.wfile.write(b"\r\n\r\n")
                self.wfile.write(payload)
                self.wfile.write(b"\r\n")
        except (BrokenPipeError, ConnectionResetError):
            return

    # ---- POST ----
    def do_POST(self) -> None:
        path = urlparse(self.path).path
        app = Handler.app
        body = self._read_json()
        if path == "/shoot":
            self._json(app.shoot(int(body.get("count", 1)), str(body.get("note", ""))))
        elif path == "/reshoot":
            self._json(app.reshoot_last(str(body.get("note", "reshoot"))))
        elif path == "/nav":
            self._json(app.move(int(body.get("delta", 1))))
        elif path == "/goto":
            self._json(app.goto(int(body.get("index", 0))))
        elif path == "/goto_distance":
            self._json(self.goto_distance(int(body.get("mm", 0))))
        elif path == "/next_pending":
            self._json(app.next_pending())
        elif path == "/mark":
            self._json(app.mark(str(body.get("state", "done"))))
        elif path == "/reset_group":
            self._json(app.reset_group())
        elif path == "/base_deg":
            self._json(app.set_base_deg(int(body.get("value", DEFAULT_BASE_DEG))))
        elif path == "/delete_last":
            files = app.session.state.files
            self._json(
                app.session.delete([str(files[-1]["filename"])])
                if files
                else {"ok": False, "error": "没有可删的"}
            )
        elif path == "/delete":
            self._json(app.session.delete([str(name) for name in body.get("files", [])]))
        elif path == "/burst":
            app.burst = max(1, min(20, int(body.get("count", 3))))
            self._json({"ok": True, "burst": app.burst})
        elif path == "/overlay":
            for key in ("detect", "lines", "quality"):
                if key in body:
                    app.overlay[key] = bool(body[key])
            self._json({"ok": True, "overlay": app.overlay})
        elif path == "/camera":
            name = str(body.get("name", ""))
            value = float(body.get("value", 0))
            self._json({"ok": app.camera.set_control(name, value), "camera": app.camera.info()})
        elif path == "/lock_exposure":
            exposure = int(body.get("exposure", 100))
            logs = app.camera.lock_exposure(exposure, int(body.get("gain", 0)))
            app.session.state.exposure = exposure
            app.session.save()
            self._json({"ok": True, "logs": logs, "camera": app.camera.info()})
        elif path == "/unlock_exposure":
            self._json({"ok": True, "logs": app.camera.unlock_exposure()})
        elif path == "/wb_temperature":
            kelvin = int(body.get("value", 4600))
            logs = app.camera.set_wb_temperature(kelvin)
            self._json({"ok": True, "kelvin": kelvin, "logs": logs, "camera": app.camera.info()})
        elif path == "/reopen":
            self._json({"ok": app.camera.open(), "camera": app.camera.info()})
        elif path == "/defaults":
            app.camera.lock_exposure(100, 0, wb=True)
            app.camera.set_control("brightness", 0)
            app.camera.set_control("contrast", 32)
            self._json({"ok": True, "camera": app.camera.info()})
        elif path == "/new_session":
            app.session.new_session(
                str(body.get("name", "")),
                str(body.get("operator", "")),
                str(body.get("site", "")),
                str(body.get("note", "")),
            )
            self._json(app.status())
        else:
            self._json({"error": "not found", "path": path}, 404)

    def goto_distance(self, mm: int) -> dict[str, Any]:
        """跳到某个距离档的第一组。"""
        app = Handler.app
        for index, group in enumerate(app.matrix):
            if group.dist_mm == mm:
                return dict(app.goto(index), found=True)
        return dict(app.status(), found=False)


# ==============================================================================
# 入口
# ==============================================================================


def parse_args() -> argparse.Namespace:
    """命令行参数。"""
    parser = argparse.ArgumentParser(description="数据采集台 · 板上浏览器版")
    parser.add_argument("--device", default="0", help="相机设备号或 /dev/video0")
    parser.add_argument("--width", type=int, default=DEFAULT_WIDTH)
    parser.add_argument("--height", type=int, default=DEFAULT_HEIGHT)
    parser.add_argument("--buffersize", type=int, default=2, help="必须 >=2，否则取流砍半")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--outdir", default=DEFAULT_OUTDIR)
    parser.add_argument(
        "--f-px", type=float, default=DEFAULT_F_PX, help="距离粗估焦距（标定后替换）"
    )
    parser.add_argument("--exposure", type=int, default=100, help="启动时锁定的曝光值（0=不锁）")
    parser.add_argument(
        "--base-deg", type=int, default=DEFAULT_BASE_DEG, help="记录到 meta.csv 的 base 角度"
    )
    parser.add_argument("--detect-every", type=int, default=3, help="每 N 帧做一次黑柱检测")
    parser.add_argument("--quality-every", type=int, default=3, help="每 N 帧算一次画质指标")
    parser.add_argument("--stream-width", type=int, default=960, help="推流画面宽度（0=不缩放）")
    parser.add_argument(
        "--work-width", type=int, default=640, help="黑柱检测的下采样宽度（0=不缩放）"
    )
    return parser.parse_args()


def detect_busy() -> str:
    """提醒是否有别的程序占着相机。"""
    try:
        done = subprocess.run(
            ["pgrep", "-af", "python3"], capture_output=True, text=True, timeout=5
        )
    except Exception:
        return ""
    keys = ("school_main", "route_main", "monitor_ui", "ring_stream_ui", "color_blob_stream")
    return "\n".join(line for line in done.stdout.splitlines() if any(key in line for key in keys))


def main() -> int:
    """入口。"""
    for stream in (sys.stdout, sys.stderr):  # nohup / 重定向下也让日志实时可见
        reconfigure = getattr(stream, "reconfigure", None)
        if reconfigure is not None:
            reconfigure(line_buffering=True)
    args = parse_args()
    busy = detect_busy()
    if busy:
        print("!! 检测到可能占用相机的进程（相机同一时刻只能一个程序用）：")
        print(busy)
        print("   建议先 pkill -f <名字>，否则本工具可能打不开相机。\n")

    app = App(args)
    if not app.camera.info().get("open"):
        print("!! 相机打不开：%s" % app.camera.error)
        return 2
    if args.exposure > 0:
        for line in app.camera.lock_exposure(args.exposure):
            print("   [lock] %s" % line)
        app.session.state.exposure = args.exposure
        app.session.save()

    Handler.app = app
    server = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    ip = "?"
    try:
        done = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=5)
        ip = done.stdout.split()[0] if done.stdout.strip() else "?"
    except Exception:
        pass
    print("=" * 68)
    print("数据采集台（板上浏览器版）已启动")
    print("  浏览器打开： http://%s:%d/" % (ip, args.port))
    print("  会话目录  ： %s" % app.session.dir)
    print(
        "  采集矩阵  ： %d 组 / 目标 %d 张"
        % (len(app.matrix), sum(g.target_shots for g in app.matrix))
    )
    print("  相机      ： %s  %s" % (args.device, app.camera.info()))
    print("  base 角度 ： %d°（写进 meta.csv）" % app.session.state.base_deg)
    print("  注意      ： 本工具不连车、不发任何串口命令；车与圆柱请手动摆位")
    print("=" * 68)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n收到 Ctrl-C，退出")
    finally:
        app.stop()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

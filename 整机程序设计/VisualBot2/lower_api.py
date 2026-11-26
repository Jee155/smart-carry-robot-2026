# -*- coding: utf-8 -*-
"""
lower_api.py —— 下位机串口 API（上位机侧唯一的"下位机入口"）
================================================================
设计目标（对应 校赛开发.md §3）：
  · 下位机只提供**空函数接口**，速度/脉冲/加速度/动作组步骤全部由上位机下发；
  · 本文件把"下发"和"执行"两件事都封成方法，主程序里看不到任何魔数；
  · 纯逻辑可测：`MockLower` 不需要串口/硬件，本机就能跑整场流程（--dry-run）。

帧格式（沿用固件）： 0xFF + cmd + 7B payload + 0xFE   共 10 字节，无校验，多字节大端
命令字：0x01~0x16 沿用旧表；本文件新增 0x20~0x24（见 校赛开发.md §3.3）

   0x20 SET_PARAM      : id_be16(2) + value_be32(4) + 0
   0x21 SET_MOTION_STEP: 见 _STEP_* 三个子类型（一条帧放不下脉冲，拆两条）
   0x22 GET_PARAM      : id_be16(2) + 0×5      ←下位机回：id_be16 + value_be32 + 0
   0x23 SAVE_PARAMS    : 0×7
   0x24 MOTION_RUN     : group(1) + slot(1) + 0×5

回归：python test_school_local.py
"""
from __future__ import annotations

import time

HEAD, TAIL = 0xFF, 0xFE

# ---------------- 命令字（新增部分） ----------------
CMD_SET_PARAM = 0x20
CMD_SET_STEP = 0x21
CMD_GET_PARAM = 0x22
CMD_SAVE_PARAMS = 0x23
CMD_MOTION_RUN = 0x24

# 旧命令（沿用）
CMD_MOVE_X_CM = 0x01        # 前后（+ 前进）
CMD_MOVE_Y_CM = 0x02        # 左右（★负=右移，见下方 _RIGHT_SIGN；以固件 chassis.c 为准）
# ★2026-09-29 新增：**毫米级**平移。固件 protocol_and_main.c 早就实现了（0x05/0x06），
#   只是上位机一直没用。为什么需要它：cm 版是 int8 整厘米，而 `move()` 里还 `abs(int(cm))`
#   截断 —— 想挪 0.5cm 会变成"挪 0cm"，车一动不动；对中只能精确到 ±1cm。
#   mm 版是 int8 毫米（±127mm），对中能到 ±1mm。
CMD_MOVE_X_MM = 0x05        # 前后（buf[1] = int8 毫米）
CMD_MOVE_Y_MM = 0x06        # 左右（buf[2] = int8 毫米，符号规则与 CM 版一致）
# ★2026-09-29 新增：**0.1° 精度**旋转（固件 0x0E）。
#   为什么需要：0x03 是 int8 **整度**，闭环每轮最小只能修 1° —— 实车跑图十几次
#   转向后车头会累积出明显歪斜。这条把分辨率提到 0.1°。
#   字段：buf[1..2] = 16 位**大端**，单位 0.1°（例 90.5° → 905；范围 ±3276.7°）。
#   ⚠️ 电机 1 步 = 1/36.34 = 0.0275°，所以 0.1° 已接近机械极限，够用。
CMD_ROTATE_MDEG = 0x0E      # 旋转（buf[1..2] = int16 大端，0.1°）
CMD_ROTATE_DEG = 0x03
# ★2026-11-19 新增：用本组固件**已有**的 0x25 精细旋转（int32 大端，1/100°）。
#   为什么加它（现场实测的两个硬伤）：
#     ① 本组固件 `26091601TEST` **没有 0x0E**（只有 0x03 和 0x25），
#        所以 SPIN_USE_MDEG 只能是 False → 旋转退回 0x03 的 **int8 整度**。
#     ② 0x03 的两个后果：
#        · 上限 ±127° —— 陀螺闭环那条路一次可能要发 180°（avoid_runner.py 的
#          `min(180.0 if can_mdeg else 90.0, ...)`），`_i8(180)` 直接 PackError 崩掉；
#        · `abs(int(deg))` 整度截断 —— 残差 0.6° 会被截成 0（车不动），
#          所以 `SPIN_TOL_DEG = 0.3` 永远达不到，闭环 3 轮后报失败。
#   ⇒ 换 0x25：int32 范围（±327°）+ 1/100° 分辨率，
#      180° 一次发得出去，闭环能真正收敛到 ±0.3° 以内。
#   字段：buf[3..6] = 32 位**大端**，单位 1/100 度（90.5° → 9050）；
#         正 = 逆时针（CCW），与 0x03 的"cw 传负值"同一套。
CMD_ROTATE_CDEG = 0x25
CMD_SHOW_QR = 0x04
CMD_TTL_M1 = 0x10           # 伸缩轴
CMD_TTL_M23 = 0x11          # 龙门双轴
CMD_TTL_M4 = 0x12           # base 轴
CMD_PLACE = 0x13            # 内建放料动作组
CMD_GRIP = 0x14             # 夹爪(★舵机): buf[1]=0 开 / 1 闭
CMD_GRIP_ANG = 0x15         # 夹爪(★舵机) 任意角度: buf[1]=0~255°
# ★2026-11-19 补：`run_group()` 第 389 行一直引用 `CMD_GRAB_VEH`，但这个常量
#   **从来没定义过** —— 只要执行到「去车载物架夹料」(BUILTIN_GRAB_VEH / 0x16)
#   就抛 `NameError: name 'CMD_GRAB_VEH' is not defined`，
#   异常直接把整个动作组打断（现场表现：报错后"动作都没有进行"）。
#   固件侧对应 `car_config.h` 的 `CMD_TTL_GRAB_VEH = 0x16`。
CMD_GRAB_VEH = 0x16         # 去车载物架夹料动作组: buf[1]=物架位 1/2/3

# 0x21 子类型
_STEP_CLEAR = 0
_STEP_HEAD = 1
_STEP_PULSES = 2
_STEP_COMMIT = 3

# 步骤类型（与 motion_profile.json 里第一个字段对应）
STEP_KIND = {"axis": 1, "grip_close": 2, "grip_open": 3, "wait": 4}

# 内建组（不走 0x21 下发，直接用旧命令）
BUILTIN_PLACE = 0xFE        # → 0x13
BUILTIN_GRAB_VEH = 0xFF     # → 0x16（slot 由 run_group 的第二参数给）

# ---------------- 参数 ID 表（与固件 params.c 对齐） ----------------
P = {
    "chassis_vel": 0x0001, "chassis_acc": 0x0002, "chassis_dec": 0x0003,
    "ttl_default_vel": 0x0010,
    "grip_close_angle": 0x0011,   # ★夹爪是舵机: 闭合角度 0~255°（不是脉冲!）
    "grip_open_angle": 0x0012,    # ★夹爪是舵机: 张开角度 0~255°
    "base_left90_pulses": 0x0020, "base_right90_pulses": 0x0021,
    "lift_up_pulses": 0x0022, "lift_down_pulses": 0x0023,
    "telescope_out_pulses": 0x0024, "telescope_in_pulses": 0x0025,
    "axes_home_speed": 0x0030,
}
# 下发后要读回校验的关键参数（防"以为设了其实没设"）
CHECKED = ["chassis_vel", "chassis_acc", "grip_close_angle", "base_left90_pulses"]


class PackError(ValueError):
    pass


def _i8(v):
    v = int(v)
    if not (-128 <= v <= 127):
        raise PackError("int8 越界: %d" % v)
    return v & 0xFF


def _be16(v):
    v = int(v) & 0xFFFF
    return (v >> 8) & 0xFF, v & 0xFF


def _be32(v):
    v = int(v)
    if not (0 <= v <= 0xFFFFFFFF):
        raise PackError("32位越界: %d" % v)
    return ((v >> 24) & 0xFF, (v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF)


def frame(cmd, b1=0, b2=0, b3=0, b4=0, b5=0, b6=0, b7=0):
    """通用帧（不限制命令字范围，0x20~0x24 也走这里）。"""
    return bytes([HEAD, int(cmd) & 0xFF,
                  b1 & 0xFF, b2 & 0xFF, b3 & 0xFF, b4 & 0xFF,
                  b5 & 0xFF, b6 & 0xFF, b7 & 0xFF, TAIL])


# ---------------- 帧构造（给回归直接断言用） ----------------
def pack_set_param(pid, value):
    a, b = _be16(pid)
    v3, v2, v1, v0 = _be32(value)
    return frame(CMD_SET_PARAM, a, b, v3, v2, v1, v0, 0)


def pack_get_param(pid):
    a, b = _be16(pid)
    return frame(CMD_GET_PARAM, a, b, 0, 0, 0, 0, 0)


def pack_save_params():
    return frame(CMD_SAVE_PARAMS)


def pack_step_clear(gid):
    return frame(CMD_SET_STEP, _STEP_CLEAR, gid, 0, 0, 0, 0, 0)


def pack_step_head(gid, idx, kind, axis, d, vel):
    return frame(CMD_SET_STEP, _STEP_HEAD, gid, idx, kind, axis, d, vel)


def pack_step_pulses(gid, idx, pulses):
    k3, k2, k1, k0 = _be32(pulses)
    return frame(CMD_SET_STEP, _STEP_PULSES, gid, idx, k3, k2, k1, k0)


def pack_step_commit(gid, nsteps):
    return frame(CMD_SET_STEP, _STEP_COMMIT, gid, nsteps, 0, 0, 0, 0)


def pack_motion_run(gid, slot=0):
    return frame(CMD_MOTION_RUN, gid, slot, 0, 0, 0, 0, 0)


def pack_move_x_cm(cm):
    return frame(CMD_MOVE_X_CM, _i8(cm))


def pack_move_y_cm(cm):
    return frame(CMD_MOVE_Y_CM, 0, _i8(cm))


def pack_move_x_mm(mm):
    """毫米级前后（0x05）。量程 ±127mm，比 cm 版精细 10 倍 —— 对中用它。"""
    return frame(CMD_MOVE_X_MM, _i8(mm))


def pack_move_y_mm(mm):
    """毫米级左右（0x06）。"""
    return frame(CMD_MOVE_Y_MM, 0, _i8(mm))


def pack_rotate_deg(deg):
    return frame(CMD_ROTATE_DEG, 0, 0, _i8(deg))


def pack_rotate_mdeg(mdeg):
    """**0.1° 精度**旋转（0x0E）：buf[1..2] = int16 **大端**，单位 0.1°。

    ★为什么要它：0x03 是 int8 整度，`abs(int(deg))` 会把 0.6° 截成 0（车不动），
      闭环每轮最小只能修 1° —— 实车跑图十几次转向后车头会累积歪斜。
    ⚠️ 范围 ±32767（即 ±3276.7°），超了直接报错而不是静默截断。
    """
    value = int(round(mdeg))
    if not -32768 <= value <= 32767:
        raise PackError("旋转量超 int16 范围: %d（上限 ±3276.7°）" % value)
    return frame(CMD_ROTATE_MDEG, (value >> 8) & 0xFF, value & 0xFF)


def pack_rotate_cdeg(cdeg):
    """**1/100° 精度**旋转（0x25）：buf[3..6] = int32 **大端**，单位 0.01°。

    ★为什么需要它（见上面 CMD_ROTATE_CDEG 的注释）：
        0x03 是 int8 整度，上限 ±127°、且 0.6° 会被截成 0，
        ⇒ 陀螺闭环既发不了 180°、也修不到 0.3° 以内。
        换成 1/100° 后，`spin_relative()` 的残差补转能真正生效。

    ★符号：**正 = 逆时针（CCW）**，与 0x03 的"cw 传负值"同一套
            （`_SPIN_SIGN = {"cw": -1, "ccw": +1}`）。
    ★范围：int32（±2147483647）⇒ 实际受固件 `Chassis_Rotate_cdeg` 的 ±235° 钳位。
    """
    v = int(round(float(cdeg)))
    v = max(-2147483648, min(2147483647, v))
    u = v & 0xFFFFFFFF
    return frame(CMD_ROTATE_CDEG, 0, 0,
                 (u >> 24) & 0xFF, (u >> 16) & 0xFF, (u >> 8) & 0xFF, u & 0xFF, 0)


def pack_grip(close_):
    """0x14 夹爪（★舵机，固件 claw.c 的 Grip_Close/Grip_Open）开/闭。
    具体角度由固件 car_config.h 的 SERVO_GRIP_OPEN / SERVO_GRIP_CLOSE 决定。"""
    return frame(CMD_GRIP, 1 if close_ else 0)


def pack_grip_angle(deg):
    """0x15 夹爪（★舵机）设任意角度 0~255°。瞄准时可设 0° 完全张开，免得爪片挡住摄像头。"""
    d = int(deg)
    if not (0 <= d <= 255):
        raise PackError("夹爪角度越界: %d（舵机 0~255°）" % d)
    return frame(CMD_GRIP_ANG, d)


def pack_ttl(axis, d, vel, pulses):
    """axis 1→0x10, 2/3→0x11, 4→0x12；buf[1]=dir, buf[2..3]=vel, buf[4..7]=pulses。"""
    cmd = {1: CMD_TTL_M1, 2: CMD_TTL_M23, 3: CMD_TTL_M23, 4: CMD_TTL_M4}.get(int(axis))
    if cmd is None:
        raise PackError("轴号只能是 1/2/3/4（收到 %r）" % axis)
    vh, vl = _be16(vel)
    k0, k1, k2, k3 = _be32(pulses)
    return frame(cmd, 0 if d == 0 else 1, vh, vl, k0, k1, k2, k3)


def pack_show_qr(code):
    """0x04：把任务码前 4 个字符用两个 be16 显示（沿用旧接口，校赛码 7 字符取前 4）。"""
    s = (str(code) + "    ")[:4]
    a = (ord(s[0]) << 8) | ord(s[1])
    b = (ord(s[2]) << 8) | ord(s[3])
    ah, al = _be16(a)
    bh, bl = _be16(b)
    return frame(CMD_SHOW_QR, 0, 0, 0, ah, al, bh, bl)


# ---------------- 左右/旋转方向符号 ----------------
# ★方向约定以**固件为准**（`CLEAN\chassis.c`，2026-09-16 对照修正）：
#     Chassis_MoveY_cm(cm):    cm >= 0 → DIR_LEFT（左移）;  cm < 0 → DIR_RIGHT（右移）
#         （`protocol_and_main.c` 的实测注释也写着"负=右, 已实测校正"）
#     Chassis_MoveX_cm(cm):    cm >= 0 → 前进;            cm < 0 → 后退
#     Chassis_Rotate_deg(deg): deg >= 0 → DIR_CCW（逆时针/左旋）; deg < 0 → DIR_CW（顺时针/右旋）
# ⚠️ 原先这里写成 _RIGHT_SIGN=+1、cw=+1 → "右移"发正值 → 车实际**左移**（已实测暴露），现已修正。
_RIGHT_SIGN = -1                       # 右移 = 发负值
_SPIN_SIGN = {"cw": -1, "ccw": +1}     # 顺时针(CW)=负值；逆时针(CCW)=正值

#: ★是否用 **0.1° 精度**的旋转命令（0x0E）。
#:   ⚠️ 需要下位机已烧 **2026-09-29 之后**的固件（含 `CMD_ROTATE_MDEG`）。
#:      老固件不认 0x0E，会把它当未知包丢掉 → `spin()` 的 ACK 会超时。
#:   ⇒ 升级顺序：**先烧固件，再更新上位机**；万一顺序反了、转向开始超时，
#:      把这里改成 `False` 即可立刻回退到老的整度命令（0x03）。
SPIN_USE_MDEG = False

#: ★是否用 **1/100° 精度**的旋转命令（0x25，本组固件已有）。
#:   ChatGPT/需求方 2026-11-19：本组固件没有 0x0E，所以 SPIN_USE_MDEG 只能是 False；
#:   但 0x25（`CMD_ROTATE_CDEG`）在固件里早就加好了并实测过（闭环 −20° 收敛到 −19.99°），
#:   **优先级：CDEG > MDEG > DEG**。它同时解决"180° 超 int8"和"整度截断"两个问题。
#:   ⚠️ 需要下位机固件含 `CMD_ROTATE_CDEG = 0x25`（本工程 26091601TEST 有）。
#:      如果换了别的老固件、转向开始 ACK 超时，把这里改成 False 即可退回 0x03。
SPIN_USE_CDEG = True


class LowerBase:
    """共同逻辑：把"名字"翻译成帧，把参数/动作组下发下去。子类只管收发的物理层。"""

    def __init__(self, verbose=True):
        self.verbose = verbose
        self.gid = {}           # 组名 -> 下发用的 id（按 profile 顺序分配）
        self.t0 = time.time()

    def _log(self, *a):
        if self.verbose:
            print("[lower] " + " ".join(str(x) for x in a), flush=True)

    # ---- 子类实现 ----
    def send(self, data, wait_ack=True, timeout=3.0):
        raise NotImplementedError
    def query(self, data, timeout=1.0):
        raise NotImplementedError

    # ---- 高层的"下发" ----
    def sync_profile(self, profile):
        """★上电后一次性同步：参数 + 动作组。返回 (ok, 详情)。"""
        ok, fail = True, []
        for name, val in (profile.get("params") or {}).items():
            pid = P.get(name)
            if pid is None:
                continue
            if not self.set_param(pid, val):
                ok = False
                fail.append("param:%s" % name)
        # 校验关键参数
        for name in CHECKED:
            pid = P.get(name)
            if pid is None:
                continue
            got = self.get_param(pid)
            want = (profile.get("params") or {}).get(name)
            if got is not None and want is not None and int(got) != int(want):
                ok = False
                fail.append("verify:%s(%s!=%s)" % (name, got, want))
        # 动作组
        self.gid = {}
        for i, (gname, steps) in enumerate((profile.get("groups") or {}).items(), start=1):
            self.gid[gname] = i
            if not self.define_group(i, steps):
                ok = False
                fail.append("group:%s" % gname)
        self._log("sync done ok=%s 组=%d %s" % (ok, len(self.gid), ("失败:" + ",".join(fail)) if fail else ""))
        return ok, fail

    def define_group(self, gid, steps):
        if not self.send(pack_step_clear(gid)):
            return False
        for idx, st in enumerate(steps):
            kind_s, axis, d, pulses, vel = (list(st) + [0, 0, 0, 0, 0])[:5]
            kind = STEP_KIND.get(str(kind_s), 1)
            # ★动作组通道的 vel 只有 1 字节（固件 MotionStep.vel = uint8_t，上限 255RPM），
            #   超过会被静默截断（300 → 44）—— 2026-09-16 实现"上电初始化搬到上位机"时发现。
            #   这里显式告警，别让它悄悄变慢/变快。
            v = int(vel)
            if v > 255:
                self._log("!! 步骤%d 速度 %d RPM 超过动作组上限 255 → 按 255 发；"
                          "要更快请用单轴命令(INIT_MODE=host)或改用 wait 分段" % (idx, v))
                v = 255
            if not self.send(pack_step_head(gid, idx, kind, int(axis), int(d), v)):
                return False
            if not self.send(pack_step_pulses(gid, idx, int(pulses))):
                return False
        return self.send(pack_step_commit(gid, len(steps)))

    def set_param(self, pid, value):
        r = self.send(pack_set_param(pid, value))
        self._log("set_param 0x%04X=%s -> %s" % (pid, value, r))
        return r

    def run_steps(self, steps, gid=7, timeout=60.0):
        """★把一组步骤**直接**下发到 gid 并立即执行（0x21×N + 0x24），不依赖 motion_profile.json。

        用途：① 上电初始化动作组（原来是固件 TTLctrl_Init 里写死的三段运动）；
              ② 动作组调试时的"整组跑"对照；③ 现场临时试动作。
        steps 格式（与固件 motion.c 的 MotionStep 一致）：
            ("axis", 轴号, 方向, 脉冲, 速度RPM)    轴号 1=伸缩 / 2(或3)=龙门 / 4=base；方向 0=正转 1=反转
            ("grip_close",)  /  ("grip_open",)  /  ("grip_angle", 角度)  /  ("wait", 毫秒)
        gid 默认 7（避开 motion_profile.json 用的 1..N；固件 MOTION_MAX_GROUPS=8 → 合法 0~7）。
        返回 True = 下位机整组执行完并回了 ACK。
        """
        steps = list(steps or [])
        if not steps:
            self._log("!! run_steps: 空动作组，忽略")
            return False
        if not self.define_group(gid, steps):
            self._log("!! run_steps: 步骤下发失败 gid=%d" % gid)
            return False
        self._log("动作组已下发 gid=%d（%d 步）：%s" % (gid, len(steps), steps))
        return self.send(pack_motion_run(gid), timeout=timeout)

    def get_param(self, pid):
        return self.query(pack_get_param(pid))

    def save_params(self):
        return self.send(pack_save_params())

    # ---- 动作执行 ----
    def run_group(self, name, slot=0):
        """执行动作组：内建组走旧命令（0x13/0x16），其余走 0x24。"""
        if name in ("BUILTIN_PLACE", "PLACE"):
            return self.send(frame(CMD_PLACE), timeout=25.0)
        if name in ("BUILTIN_GRAB_VEH", "GRAB_VEH"):
            s = int(slot) or 1
            return self.send(frame(CMD_GRAB_VEH, s), timeout=25.0)
        gid = self.gid.get(name)
        if gid is None:
            self._log("!! 未定义的组:", name)
            return False
        return self.send(pack_motion_run(gid, slot), timeout=25.0)

    def move(self, direction, cm):
        """direction: fwd/back/left/right；cm 正数。"""
        d = str(direction).lower()
        cm = abs(int(cm))
        if d in ("fwd", "forward", "front"):
            return self.send(pack_move_x_cm(+cm), timeout=10.0)
        if d in ("back", "backward", "rear"):
            return self.send(pack_move_x_cm(-cm), timeout=10.0)
        if d == "right":
            return self.send(pack_move_y_cm(_RIGHT_SIGN * cm), timeout=10.0)
        if d == "left":
            return self.send(pack_move_y_cm(-_RIGHT_SIGN * cm), timeout=10.0)
        raise PackError("未知方向: %r" % direction)

    def move_mm(self, direction, mm):
        """**毫米级**平移（direction: fwd/back/left/right；mm 正数）。

        与 `move()`（厘米版）的区别只有协议命令码：cm 走 0x01/0x02、mm 走 0x05/0x06，
        符号规则完全一致（右移照样过 `_RIGHT_SIGN`）。

        ★为什么要它：cm 版最后是 `abs(int(cm))`，**0.5cm 会被截成 0 → 车不动**；
        对中这种微调必须用 mm，否则永远只能精确到 ±1cm。
        ⚠️ 量程 ±127mm（int8 字段）；长距离移动仍走 cm 版。
        """
        d = str(direction).lower()
        mm = abs(int(mm))
        if mm > 127:
            raise PackError("毫米位移超 int8 范围: %d（上限 ±127mm）" % mm)
        if d in ("fwd", "forward", "front"):
            return self.send(pack_move_x_mm(+mm), timeout=10.0)
        if d in ("back", "backward", "rear"):
            return self.send(pack_move_x_mm(-mm), timeout=10.0)
        if d == "right":
            return self.send(pack_move_y_mm(_RIGHT_SIGN * mm), timeout=10.0)
        if d == "left":
            return self.send(pack_move_y_mm(-_RIGHT_SIGN * mm), timeout=10.0)
        raise PackError("未知方向: %r" % direction)

    def spin(self, direction, deg):
        """旋转 `deg` 度，**支持小数（1/100° 精度）**。

        ★三条路，按能力从高到低选（2026-11-19 重排）：
            ① `SPIN_USE_CDEG` → 0x25，int32 **1/100°**（本组固件 26091601TEST 有）
               ⇒ 180° 一次发得出去；残差 0.6° 也能命令 → 陀螺闭环能压到 ±0.3°
            ② `SPIN_USE_MDEG` → 0x0E，int16 0.1°（**本组固件没有，留作别的固件用**）
            ③ 都没有 → 0x03，int8 整度（上限 ±127°、截断）
        为什么必须优先 ①：② 的固件没有时，③ 会让
          · `car.spin(180)` 抛 PackError（陀螺闭环一次要发 180°）
          · `car.spin(0.6)` 截断成 0（残差修不动）
        ⚠️ 想强制回老行为（整度）用 `spin_int()`。
        """
        s = _SPIN_SIGN.get(str(direction).lower())
        if s is None:
            raise PackError("自旋方向只能是 cw/ccw")
        if SPIN_USE_CDEG:
            return self.send(pack_rotate_cdeg(s * round(float(deg) * 100)),
                             timeout=12.0)
        if SPIN_USE_MDEG:
            return self.send(pack_rotate_mdeg(s * round(float(deg) * 10)), timeout=12.0)
        return self.send(pack_rotate_deg(s * abs(int(deg))), timeout=12.0)

    def spin_int(self, direction, deg):
        """老版整度旋转（0x03，int8）—— 留着手动对比/回退用。"""
        s = _SPIN_SIGN.get(str(direction).lower())
        if s is None:
            raise PackError("自旋方向只能是 cw/ccw")
        return self.send(pack_rotate_deg(s * abs(int(deg))), timeout=12.0)

    def grip(self, close_=True, angle=None):
        """夹爪是★舵机★（不是 TTL 电机）：angle 给了就走 0x15 设角度，否则 0x14 开/闭。"""
        if angle is not None:
            return self.send(pack_grip_angle(angle), timeout=5.0)
        return self.send(pack_grip(close_), timeout=5.0)

    def ttl(self, axis, d, vel, pulses):
        return self.send(pack_ttl(axis, d, vel, pulses), timeout=8.0)

    def show_qr(self, code):
        return self.send(pack_show_qr(code))

    def stop(self):
        return self.send(frame(CMD_MOVE_X_CM, 0), timeout=2.0)


class LowerLinkError(RuntimeError):
    """串口掉线（USB 断了 / 被别的进程抢占 / 动力电把 USB 拉垮）。

    2026-09-16 现场：最后一段"右移 120cm"时 pyserial 抛
    `device reports readiness to read but returned no data (device disconnected or
    multiple access on port?)` → 主程序直接带 traceback 崩掉、退出码非 0。
    现在统一包成这个异常：`school_main` 捕获后打印排查步骤并**干净停机**
    （不再甩 traceback，也不会带着坏通信继续瞎跑）。
    """


class SerialLower(LowerBase):
    """真实串口（pyserial 延迟 import，本机没装也能 import 本模块）。"""

    def __init__(self, port="/dev/ttyUSB0", baud=115200, timeout=0.5, verbose=True):
        super().__init__(verbose)
        import glob                                    # noqa: F401
        import serial                                  # 延迟 import
        self._serial = serial
        self.want_port = port
        self.baud, self.rw_timeout = baud, timeout
        self.port = port
        self.ser = self._open_first_ok(port)
        self.ser.reset_input_buffer()
        self._log("串口已打开 %s @%d" % (self.port, baud))

    def _open_first_ok(self, port):
        """打开串口；给定口打不开时**自动扫** `/dev/ttyUSB*` `/dev/ttyACM*` 找一个能开的。

        为什么要自动扫：USB 转串口（CH340）**每次插拔后设备号会递增**
        （ttyUSB0 → ttyUSB1 → …）。2026-09-17 现场就撞上：`/dev/ttyUSB0` 突然消失，
        dmesg 显示 USB 断连后重连被分到了 **ttyUSB1**，于是主程序直接甩 traceback。
        自动找 + 明确打印"最终用了哪个"，比让人对着报错猜强得多。
        """
        import glob
        cands = [port] + sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
        tried, last_err = [], None
        for p in cands:
            if p in tried:
                continue
            tried.append(p)
            try:
                ser = self._serial.Serial(p, self.baud, timeout=self.rw_timeout)
                self.port = p
                if p != port:
                    self._log("!! 请求的 %s 打不开 → **自动改用 %s**（要固定就加 `--port %s`）"
                              % (port, p, p))
                return ser
            except self._serial.SerialException as e:
                last_err = e
        raise LowerLinkError(
            "串口打不开（试过：%s）：%r\n"
            "   · `ls /dev/ttyUSB*` 看有没有设备；没有 → 下位机没插 / USB 掉了（`dmesg | tail -20`）\n"
            "   · 有设备却报占用 → `pgrep -af python3` 看谁占着，`pkill -f <名字>`\n"
            "   · **设备号会变**（ttyUSB0 ↔ ttyUSB1）→ 用 `--port /dev/ttyUSB1`，"
            "或建一条 udev 规则固定成 /dev/stm32（见 上位机快速上手.md）"
            % (", ".join(tried), last_err)) from last_err

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    # ---- 掉线自愈：写失败先重开一次，仍失败才算真掉线 ----
    def _reopen(self, wait_s=20.0):
        """重开串口；**等设备回来**（每 0.5s 试一次，最多 wait_s 秒）。

        ★为什么不是"试一次就放弃"：底盘步进电机一启动，USB 上常有电气冲击，
          内核 hub 驱动会直接禁用端口并在日志里写 `disabled by hub (EMI?)`
          （2026-09-17 现场实测就是这个），随后**内核通常 0.3~20 秒内自己把设备重新枚举回来**
          （ttyUSB0 会重新出现）。所以这段等待能救回绝大多数"瞬时掉线"，而不是一掉就废。
        """
        try:
            self.close()
        except Exception:                                        # noqa: BLE001
            pass
        t0, last = time.time(), None
        while time.time() - t0 < max(0.0, wait_s):
            try:
                self.ser = self._serial.Serial(self.port, self.baud, timeout=self.rw_timeout)
                self.ser.reset_input_buffer()
                self._log("串口已重开 %s @%d（等了 %.1fs）"
                          % (self.port, self.baud, time.time() - t0))
                return True
            except Exception as e:                               # noqa: BLE001
                last = e
            time.sleep(0.5)
        self._log("!! 串口 %.0fs 内没能重开：%r" % (wait_s, last))
        return False

    def _write(self, data):
        try:
            self.ser.write(data)
            self.ser.flush()
            return
        except self._serial.SerialException as e:
            self._log("!! 串口写失败：%r → 尝试重开一次" % e)
        if not self._reopen():
            raise LowerLinkError("串口 %s 写不进去（USB 掉线/被别的进程占用）" % self.port)
        try:
            self.ser.write(data)
            self.ser.flush()
        except self._serial.SerialException as e:
            raise LowerLinkError("串口 %s 重开后仍写不进：%r" % (self.port, e)) from e

    def _read1(self, retry=True):
        """读 1 字节。

        ★失败时先尝试**重开串口一次**再读 —— USB 转串口瞬时抖动 / 设备号漂移很常见
        （2026-09-17 现场：跑图第一段右移就看不了 ACK，报
        `device reports readiness to read but returned no data`）。
        重开走的是同一个路径名（如 `/dev/stm32`），udev 软链会自动跟到新的 ttyUSB*。
        """
        try:
            return self.ser.read(1)
        except self._serial.SerialException as e:
            if retry and self._reopen():
                try:
                    return self.ser.read(1)
                except self._serial.SerialException as e2:
                    raise LowerLinkError("串口 %s 重开后仍读失败：%r" % (self.port, e2)) from e2
            raise LowerLinkError(
                "串口 %s 读失败：%r\n"
                "   · USB 线松动/被车拖动（换线换口、扎带固定）\n"
                "   · 动力电把 USB 拉垮（电机一起步就掉 → 供电分开）\n"
                "   · 被别的进程占用：pgrep -af python3"
                % (self.port, e)) from e

    def _read_frame(self, timeout=1.0, expect=None):
        """读一帧: 0xFF ... 0xFE。
        expect 给了就按定长读 —— 参数值里可能含 0xFE, 只靠包尾会误截(0x22 读回就踩过)。"""
        t0 = time.time()
        buf = bytearray()
        while time.time() - t0 < timeout:
            b = self._read1()
            if not b:
                continue
            buf += b
            if expect and len(buf) >= expect:
                return bytes(buf[:expect])
            if len(buf) >= 2 and buf[0] == HEAD and buf[-1] == TAIL:
                return bytes(buf)
            if len(buf) > 32:                          # 防跑飞
                buf = buf[-2:]
        return None

    def send(self, data, wait_ack=True, timeout=3.0):
        """发一条命令并等 ACK。

        ★外层这层 try 是"掉线自愈"：`_write`/`_read1` 内部遇到 USB 掉线会尝试重开串口
        （并**等设备回来**，见 `_reopen`）。如果它把设备等回来了，这里就把这条命令**重发一次**，
        避免"底盘刚起步时 USB 被 EMI 干扰了一下"直接丢掉一条动作。
        """
        try:
            return self._send_once(data, wait_ack, timeout)
        except LowerLinkError:
            if getattr(self.ser, "is_open", False):
                self._log("!! 掉线后已恢复 → 重发一次 cmd=0x%02X" % data[1])
                return self._send_once(data, wait_ack, timeout)
            raise

    def _send_once(self, data, wait_ack=True, timeout=3.0):
        self._write(data)
        if not wait_ack:
            return True
        cmd = data[1]
        t0 = time.time()
        while time.time() - t0 < timeout:
            f = self._read_frame(timeout=0.5)
            # 兼容两种固件:
            #   · 旧固件(26090901TEST): 所有命令统一回 FF 01 FE(PKT_ACK_DONE)
            #   · 新固件(26091601TEST): 0x20~0x24 回显命令字, 旧命令仍回 01
            if f and len(f) >= 3 and (f[1] == cmd or f[1] == 0x01):
                return True
        self._log("!! ACK 超时 cmd=0x%02X（%.1fs）" % (cmd, timeout))
        return False

    def query(self, data, timeout=1.0):
        """读参数(0x22): 固件回 FF 22 idH idL v3 v2 v1 v0 FE(10 字节)。"""
        self._write(data)
        t0 = time.time()
        while time.time() - t0 < timeout:
            f = self._read_frame(timeout=0.5, expect=10)
            if f and len(f) >= 9 and f[1] == data[1]:
                return (f[4] << 24) | (f[5] << 16) | (f[6] << 8) | f[7]
        return None


class MockLower(LowerBase):
    """干跑用：不发串口，记录调用序列 + 模拟耗时；--dry-run / 本机回归都用它。"""

    def __init__(self, verbose=True, speed=20.0):
        super().__init__(verbose)
        self.calls = []
        self.params = {}
        self.groups = {}
        self.t_sim = 0.0
        self.speed = speed          # 模拟"每秒走多少 cm/度"，只为打印节奏感

    def _rec(self, kind, **kw):
        self.calls.append((kind, kw))

    def send(self, data, wait_ack=True, timeout=3.0):
        cmd = data[1]
        self._rec("frame", cmd="0x%02X" % cmd, raw=data.hex())
        if cmd == CMD_SET_PARAM:
            pid = (data[2] << 8) | data[3]
            self.params[pid] = (data[4] << 24) | (data[5] << 16) | (data[6] << 8) | data[7]
        elif cmd == CMD_SET_STEP:
            # 帧布局: [0]FF [1]21 [2]子类型 [3]gid [4]idx [5..8]各字段  ← 别数错偏移
            sub = data[2] & 0xFF
            gid = data[3] & 0xFF
            if sub == _STEP_CLEAR:
                self.groups[gid] = []
            elif sub == _STEP_HEAD:
                idx = data[4]
                g = self.groups.setdefault(gid, [])
                while len(g) <= idx:
                    g.append({})
                g[idx] = {"kind": data[5], "axis": data[6], "dir": data[7], "vel": data[8]}
            elif sub == _STEP_PULSES:
                g = self.groups.setdefault(gid, [])
                idx = data[4]
                if idx < len(g):
                    g[idx]["pulses"] = ((data[5] << 24) | (data[6] << 16)
                                        | (data[7] << 8) | data[8])
        self._sim_sleep(0.01)
        return True

    def query(self, data, timeout=1.0):
        pid = (data[2] << 8) | data[3]
        return self.params.get(pid)

    def _sim_sleep(self, sec):
        self.t_sim += sec
        time.sleep(0.002)           # 真睡一点点，避免日志爆速

    def move(self, direction, cm):
        self._rec("move", dir=direction, cm=cm)
        self._sim_sleep(abs(cm) / self.speed)
        return True

    def spin(self, direction, deg):
        self._rec("spin", dir=direction, deg=deg)
        self._sim_sleep(abs(deg) / (self.speed * 2))
        return True

    def run_group(self, name, slot=0):
        self._rec("run_group", name=name, slot=slot)
        self._sim_sleep(0.05)
        return True

    def grip(self, close_=True, angle=None):
        self._rec("grip", close=bool(close_), angle=angle)
        self._sim_sleep(0.02)
        return True

    def ttl(self, axis, d, vel, pulses):
        self._rec("ttl", axis=axis, dir=d, vel=vel, pulses=pulses)
        self._sim_sleep(0.02)
        return True

    def stop(self):
        self._rec("stop")
        return True

    def show_qr(self, code):
        self._rec("show_qr", code=code)
        return True

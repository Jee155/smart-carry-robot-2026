#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""由 route_plan.py 自动生成 —— 启停区1，障碍槽位[5, 9]

    总路程 9125 mm，15 个动作。
    执行逻辑全在 route_exec.py 里（符号配置 / 分段纠偏 / 距离修正）。

    直接跑：  python3 -u route_gen.py           # 会等你按回车
             python3 -u route_gen.py --auto    # 跳过确认
"""
BASIS = "启停区1  +  障碍槽位[5, 9]  （人工指定，非自动识别）"
ACTIONS = [('fwd', 200.0, 0.0), ('spin_closed', -90.0, 0.45), ('fwd', 1800.0, 0.0), ('spin_closed', 90.0, 0.45), ('fwd', 1700.0, 0.0), ('spin_closed', 90.0, 0.45), ('fwd', 750.0, 0.0), ('spin_closed', 180.0, 0.45), ('fwd', 875.0, 0.0), ('spin_closed', -90.0, 0.45), ('fwd', 1875.0, 0.0), ('spin_closed', -90.0, 0.45), ('fwd', 1925.0, 0.0), ('spin_closed', 90.0, 0.45), ('fwd', 25.0, 0.0)]


if __name__ == "__main__":
    import os
    import sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import route_exec as RE
    sys.argv = ["route_exec", "--file", os.path.abspath(__file__)] + sys.argv[1:]
    raise SystemExit(RE.main())

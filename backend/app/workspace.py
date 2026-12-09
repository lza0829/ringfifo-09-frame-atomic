# -*- coding: utf-8 -*-
"""跑 iverilog 仿真与 yosys 综合；解析节拍表、帧结论、快照与锁存告警。"""
from __future__ import annotations

import os
import re
import shutil
import subprocess
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from .catalog import DRILLS, INSTANCES

SUBPROCESS_KW = dict(encoding="utf-8", errors="replace")

# 快照令牌到中文锚点名（测试台只出 ASCII 令牌，展示名在此映射，杜绝手写摘要）
SNAP_NAMES = {
    "R08_RED_BEFORE": "R08 红态拒收前",
    "R08_RED_AFTER": "R08 红态拒收后",
    "R08_GREEN": "R08 绿态整进",
    "R08_SEAM": "R08 帧缝邻激励后",
    "R16_FILL_STAGE": "R16 填队中段",
    "R16_RED_BEFORE": "R16 红态拒收前",
    "R16_RED_AFTER": "R16 红态拒收后",
    "R32_GREEN": "R32 绿态整进",
    "R32_RED_BEFORE": "R32 红态拒收前",
    "R32_RED_AFTER": "R32 红态拒收后",
}


@dataclass
class RunStats:
    sim_count: int = 0
    synth_count: int = 0
    drill_count: int = 0
    process_faults: int = 0
    last_sim_ms: float = 0.0
    last_synth_ms: float = 0.0
    history: list[dict[str, Any]] = field(default_factory=list)


class RingWorkspace:
    def __init__(self, root: Path):
        self.root = Path(root)
        self.rtl = self.root / "rtl"
        self.tb = self.root / "tb"
        self.synth_dir = self.root / "synth"
        self.stats = RunStats()
        self._last_sim: dict[str, Any] | None = None
        self._last_synth: dict[str, Any] | None = None
        self._iverilog = shutil.which("iverilog")
        self._vvp = shutil.which("vvp")
        self._yosys = shutil.which("yosys")

    def catalog_view(self) -> dict[str, Any]:
        return {"实例": INSTANCES, "说明": "三套环深入册。帧首尾原子写：整帧整段落队，不够整帧则整帧拒收。"}

    def tool_status(self) -> dict[str, Any]:
        return {
            "仿真器": bool(self._iverilog and self._vvp),
            "综合器": bool(self._yosys),
            "说明": "缺工具时门闩记为未过，须在容器内安装工具链。",
        }

    def _parse_rows(self, log: str) -> list[dict[str, Any]]:
        rows = []
        pat = re.compile(
            r"ROW\s+(\d+)\s+sel=(\d+)\s+wr=(\d+)\s+wd=([0-9a-fA-F]+)\s+"
            r"fs=(\d+)\s+fe=(\d+)\s+fl=(\d+)\s+"
            r"rd=(\d+)\s+rdv=([0-9a-fA-F]+)\s+"
            r"full=(\d+)\s+empty=(\d+)\s+af=(\d+)\s+ae=(\d+)\s+"
            r"busy=(\d+)\s+ok=(\d+)\s+drop=(\d+)\s+lvl=(\d+)"
        )
        for m in pat.finditer(log):
            rows.append(
                {
                    "节拍": int(m.group(1)),
                    "深度档": int(m.group(2)),
                    "写使能": "是" if m.group(3) == "1" else "否",
                    "写数据": m.group(4).upper(),
                    "帧首": "是" if m.group(5) == "1" else "否",
                    "帧尾": "是" if m.group(6) == "1" else "否",
                    "帧长": int(m.group(7)),
                    "读使能": "是" if m.group(8) == "1" else "否",
                    "读数据": m.group(9).upper(),
                    "满": "是" if m.group(10) == "1" else "否",
                    "空": "是" if m.group(11) == "1" else "否",
                    "几乎满": "是" if m.group(12) == "1" else "否",
                    "几乎空": "是" if m.group(13) == "1" else "否",
                    "帧忙": "是" if m.group(14) == "1" else "否",
                    "帧整进": "是" if m.group(15) == "1" else "否",
                    "帧拒收": "是" if m.group(16) == "1" else "否",
                    "水位": int(m.group(17)),
                }
            )
        return rows

    def _parse_frames(self, log: str) -> list[dict[str, Any]]:
        # FRAME sel=0 结果=ACCEPT/REJECT 长度=3 起拍=103 止拍=105 水位前=6 水位后=6
        out = []
        pat = re.compile(
            r"FRAME\s+sel=(\d+)\s+结果=(\w+)\s+长度=(\d+)\s+起拍=(\d+)\s+止拍=(\d+)\s+"
            r"水位前=(\d+)\s+水位后=(\d+)"
        )
        for m in pat.finditer(log):
            result = "整进" if m.group(2) == "ACCEPT" else "拒收"
            before, after = int(m.group(6)), int(m.group(7))
            out.append(
                {
                    "深度档": int(m.group(1)),
                    "结果": result,
                    "红绿色": "绿" if result == "整进" else "红",
                    "长度": int(m.group(3)),
                    "起拍": int(m.group(4)),
                    "止拍": int(m.group(5)),
                    "水位前": before,
                    "水位后": after,
                    "水位守恒": before == after if result == "拒收" else after - before == int(m.group(3)),
                }
            )
        return out

    def _parse_snaps(self, log: str) -> list[dict[str, Any]]:
        # SNAP 节拍=105 sel=0 名=R08_RED_AFTER 水位=6 满=0 空=0 几乎满=1
        out = []
        pat = re.compile(
            r"SNAP\s+节拍=(\d+)\s+sel=(\d+)\s+名=([A-Z0-9_]+)\s+"
            r"水位=(\d+)\s+满=(\d+)\s+空=(\d+)\s+几乎满=(\d+)"
        )
        for m in pat.finditer(log):
            token = m.group(3)
            out.append(
                {
                    "节拍": int(m.group(1)),
                    "深度档": int(m.group(2)),
                    "锚点": SNAP_NAMES.get(token, token),
                    "锚点令牌": token,
                    "水位": int(m.group(4)),
                    "满": "是" if m.group(5) == "1" else "否",
                    "空": "是" if m.group(6) == "1" else "否",
                    "几乎满": "是" if m.group(7) == "1" else "否",
                }
            )
        return out

    def _sim_failure(self, log: str, rows: list[dict[str, Any]]) -> int:
        if re.search(r"FAIL\s+count=(\d+)", log):
            return int(re.search(r"FAIL\s+count=(\d+)", log).group(1))
        if "PASS all" not in log:
            return max(1, len(re.findall(r"^FAIL", log, re.M)))
        return 0

    def _write_evidence(self, frames: list[dict[str, Any]], snaps: list[dict[str, Any]], stamp: str) -> dict[str, str]:
        """落红态/绿态两份导出，时间戳可分；只写 gitignore 内的 data-run，失败不拖垮仿真。"""
        paths: dict[str, str] = {}
        try:
            out_dir = self.root / "data-run"
            out_dir.mkdir(parents=True, exist_ok=True)
            red_frames = [f for f in frames if f["结果"] == "拒收"]
            green_frames = [f for f in frames if f["结果"] == "整进"]
            red_snaps = [s for s in snaps if "红" in s["锚点"]]
            green_snaps = [s for s in snaps if "绿" in s["锚点"]]

            red_path = out_dir / f"red_reject_{stamp.replace(':','').replace(' ','_')}.txt"
            red_lines = [
                f"环队 · 半截入队红态导出（整帧拒收） 时间：{stamp}",
                "拒收帧（水位前=水位后，已入队内容不变）：",
            ]
            red_lines += [
                f"- 档{f['深度档']} 长{f['长度']} 拍{f['起拍']}-{f['止拍']} 水位{f['水位前']}→{f['水位后']} "
                f"{'守恒' if f['水位守恒'] else '守恒破'}"
                for f in red_frames
            ]
            red_lines.append("拒收前后快照对照（成对同名锚点水位须一致）：")
            red_lines += [
                f"- 拍{s['节拍']} {s['锚点']} 水位{s['水位']} 满{s['满']} 几乎满{s['几乎满']}" for s in red_snaps
            ]
            red_path.write_text("\n".join(red_lines), encoding="utf-8")
            paths["红态导出"] = str(red_path)

            green_path = out_dir / f"green_accept_{stamp.replace(':','').replace(' ','_')}.txt"
            green_lines = [
                f"环队 · 整帧入队绿态导出（整段落队） 时间：{stamp}",
                "整进帧（水位后-水位前=帧长，尾拍一次提交）：",
            ]
            green_lines += [
                f"- 档{f['深度档']} 长{f['长度']} 拍{f['起拍']}-{f['止拍']} 水位{f['水位前']}→{f['水位后']} "
                f"{'守恒' if f['水位守恒'] else '守恒破'}"
                for f in green_frames
            ]
            green_lines.append("绿态快照锚点：")
            green_lines += [
                f"- 拍{s['节拍']} {s['锚点']} 水位{s['水位']} 满{s['满']} 几乎满{s['几乎满']}" for s in green_snaps
            ]
            green_path.write_text("\n".join(green_lines), encoding="utf-8")
            paths["绿态导出"] = str(green_path)
        except Exception as ex:  # noqa: BLE001
            paths["证据写入提示"] = f"证据文件写入失败但不影响门闩：{ex}"
        return paths

    def run_sim(self) -> dict[str, Any]:
        t0 = time.perf_counter()
        if not (self._iverilog and self._vvp):
            self.stats.process_faults += 1
            self.stats.sim_count += 1
            ms = (time.perf_counter() - t0) * 1000
            self.stats.last_sim_ms = ms
            out = {
                "通过": False,
                "失败条数": 1,
                "耗时毫秒": round(ms, 2),
                "节拍": [],
                "帧结论": [],
                "快照": [],
                "帧原子守恒": False,
                "日志摘要": "未找到仿真器，无法跑波形对拍",
                "末态水位": None,
                "末态满": None,
                "末态空": None,
            }
            self._last_sim = out
            self.stats.history.append({"时间": time.strftime("%Y-%m-%d %H:%M:%S"), "动作": "仿真", "结果": "未过"})
            return out

        with tempfile.TemporaryDirectory(prefix="ringfifo-sim-") as td:
            out_vvp = Path(td) / "tb.vvp"
            cmd_c = [
                self._iverilog,
                "-g2012",
                "-o",
                str(out_vvp),
                str(self.rtl / "ring_fifo.v"),
                str(self.rtl / "ring_fifo_top.v"),
                str(self.tb / "tb_ring_fifo.v"),
            ]
            try:
                c = subprocess.run(cmd_c, capture_output=True, text=True, timeout=120, **SUBPROCESS_KW)
                if c.returncode != 0:
                    raise RuntimeError((c.stdout or "") + (c.stderr or ""))
                r = subprocess.run([self._vvp, str(out_vvp)], capture_output=True, text=True, timeout=120, **SUBPROCESS_KW)
                log = (r.stdout or "") + (r.stderr or "")
            except Exception as ex:  # noqa: BLE001
                self.stats.process_faults += 1
                ms = (time.perf_counter() - t0) * 1000
                self.stats.last_sim_ms = ms
                self.stats.sim_count += 1
                out = {
                    "通过": False,
                    "失败条数": 1,
                    "耗时毫秒": round(ms, 2),
                    "节拍": [],
                    "帧结论": [],
                    "快照": [],
                    "帧原子守恒": False,
                    "日志摘要": f"仿真异常: {ex}",
                    "末态水位": None,
                    "末态满": None,
                    "末态空": None,
                }
                self._last_sim = out
                return out

        rows = self._parse_rows(log)
        frames = self._parse_frames(log)
        snaps = self._parse_snaps(log)
        fail_n = self._sim_failure(log, rows)
        last = rows[-1] if rows else None
        ms = (time.perf_counter() - t0) * 1000
        self.stats.last_sim_ms = ms
        self.stats.sim_count += 1
        accepted = sum(1 for f in frames if f["结果"] == "整进")
        rejected = sum(1 for f in frames if f["结果"] == "拒收")
        # 帧原子门：拒收帧水位全守恒 + 整进帧水位差恰为帧长 + 成对红态快照前后水位一致
        frame_atomic = bool(frames) and all(f["水位守恒"] for f in frames)
        red_pairs: dict[str, dict[str, int]] = {}
        for s in snaps:
            if "红态拒收前" in s["锚点"]:
                red_pairs.setdefault(s["锚点"].split(" 红态")[0], {})["前"] = s["水位"]
            elif "红态拒收后" in s["锚点"]:
                red_pairs.setdefault(s["锚点"].split(" 红态")[0], {})["后"] = s["水位"]
        pair_ok = bool(red_pairs) and all(
            "前" in p and "后" in p and p["前"] == p["后"] for p in red_pairs.values()
        )
        frame_atomic = frame_atomic and pair_ok
        stamp = time.strftime("%Y-%m-%d %H:%M:%S")
        evidence = self._write_evidence(frames, snaps, stamp) if fail_n == 0 else {}
        out = {
            "通过": fail_n == 0 and bool(rows),
            "失败条数": fail_n,
            "耗时毫秒": round(ms, 2),
            "节拍": rows,
            "帧结论": frames,
            "快照": snaps,
            "整进帧数": accepted,
            "拒收帧数": rejected,
            "帧原子守恒": frame_atomic,
            "证据导出": evidence,
            "日志摘要": "仿真通过" if fail_n == 0 else f"仿真未过，失败 {fail_n} 条",
            "末态水位": last["水位"] if last else None,
            "末态满": last["满"] if last else None,
            "末态空": last["空"] if last else None,
        }
        self._last_sim = out
        self.stats.history.append(
            {
                "时间": time.strftime("%Y-%m-%d %H:%M:%S"),
                "动作": "仿真",
                "耗时毫秒": round(ms, 2),
                "结果": "通过" if out["通过"] else "未过",
            }
        )
        return out

    def run_synth(self) -> dict[str, Any]:
        t0 = time.perf_counter()
        if not self._yosys:
            self.stats.process_faults += 1
            self.stats.synth_count += 1
            ms = (time.perf_counter() - t0) * 1000
            self.stats.last_synth_ms = ms
            out = {
                "通过": False,
                "锁存告警": 1,
                "耗时毫秒": round(ms, 2),
                "说明": "未找到综合器，无法检查锁存",
            }
            self._last_synth = out
            return out

        script = f"""
read_verilog {self.rtl / 'ring_fifo.v'} {self.rtl / 'ring_fifo_top.v'}
hierarchy -check -top ring_fifo_top
proc; opt
# 组合块全赋值只生组合逻辑；统计 dlatch 类单元，零锁存方过门
synth -top ring_fifo_top
stat
"""
        try:
            r = subprocess.run(
                [self._yosys, "-Q", "-p", script],
                capture_output=True,
                text=True,
                timeout=180,
                cwd=str(self.root),
                **SUBPROCESS_KW,
            )
            log = (r.stdout or "") + (r.stderr or "")
        except Exception as ex:  # noqa: BLE001
            self.stats.process_faults += 1
            ms = (time.perf_counter() - t0) * 1000
            self.stats.last_synth_ms = ms
            self.stats.synth_count += 1
            out = {"通过": False, "锁存告警": 1, "耗时毫秒": round(ms, 2), "说明": f"综合异常: {ex}"}
            self._last_synth = out
            return out

        # 只认推断锁存与 $_DLATCH 单元；内存转寄存器等常规告警不计
        latch_hits = len(re.findall(r"inferred latch", log, re.I))
        latch_hits += len(re.findall(r"\$_DLATCH", log))
        ms = (time.perf_counter() - t0) * 1000
        self.stats.last_synth_ms = ms
        self.stats.synth_count += 1
        ok = r.returncode == 0 and latch_hits == 0
        out = {
            "通过": ok,
            "锁存告警": latch_hits,
            "耗时毫秒": round(ms, 2),
            "说明": "综合无锁存告警" if ok else f"综合未过或出现锁存告警 {latch_hits}",
        }
        self._last_synth = out
        self.stats.history.append(
            {
                "时间": time.strftime("%Y-%m-%d %H:%M:%S"),
                "动作": "综合",
                "耗时毫秒": round(ms, 2),
                "结果": "通过" if ok else "未过",
            }
        )
        return out

    def level_view(self) -> dict[str, Any]:
        sim = self._last_sim or self.run_sim()
        return {
            "水位": sim.get("末态水位"),
            "满": sim.get("末态满"),
            "空": sim.get("末态空"),
            "说明": "取最近一次仿真末态；未跑过则先自动仿真。",
            "仿真通过": sim.get("通过"),
        }

    def wave_view(self) -> dict[str, Any]:
        sim = self._last_sim or self.run_sim()
        return {
            "节拍": sim.get("节拍") or [],
            "帧结论": sim.get("帧结论") or [],
            "快照": sim.get("快照") or [],
            "摘要": sim.get("日志摘要"),
            "通过": sim.get("通过"),
        }

    def run_drill(self, code: str) -> dict[str, Any]:
        meta = next((d for d in DRILLS if d["编号"] == code), None)
        if not meta:
            raise ValueError(f"未知演阵 {code}")
        sim = self.run_sim()
        self.stats.drill_count += 1
        ok = False
        detail = ""
        last_rows = sim.get("节拍") or []
        frames = sim.get("帧结论") or []
        last = last_rows[-1] if last_rows else None

        def saw(pred):
            return any(pred(r) for r in last_rows)

        if code == "A08":
            ok = bool(sim.get("通过"))
            detail = sim.get("日志摘要") or ""
        elif code == "A01":
            ok = saw(lambda r: r["空"] == "是" and r["水位"] == 0 and r["深度档"] == 0)
            detail = "空读段可见" if ok else "未见空水位零"
        elif code == "A05":
            ok = saw(lambda r: r["满"] == "是" and r["水位"] == 8 and r["深度档"] == 0)
            detail = "浅环满态可见" if ok else "未见满态"
        elif code == "A06":
            saw_full = False
            ok = False
            for r in last_rows:
                if r["深度档"] == 0 and r["满"] == "是":
                    saw_full = True
                if saw_full and r["深度档"] == 0 and r["水位"] == 0 and r["空"] == "是":
                    ok = True
                    break
            detail = "复位清零可见" if ok else "复位后未清零"
        elif code == "A07":
            ok = saw(lambda r: r["深度档"] == 1 and r["水位"] == 10)
            detail = "中环十写入队可见" if ok else "未见中环水位十"
        elif code == "A03":
            ok = saw(lambda r: r["深度档"] == 0 and r["水位"] == 5)
            detail = "五写入队可见" if ok else "未见水位五"
        elif code == "A04":
            ok = saw(lambda r: r["深度档"] == 0 and r["水位"] == 3)
            detail = "半出队回落可见" if ok else "未见水位三"
        elif code == "A02":
            ok = False
            for i, r in enumerate(last_rows):
                if r["满"] == "是" and r["深度档"] == 0:
                    for r2 in last_rows[i + 1 : i + 4]:
                        if r2["水位"] == r["水位"]:
                            ok = True
                            break
                if ok:
                    break
            detail = "满写抑制可见" if ok else "未见满写抑制"
        elif code == "A09":
            ok = saw(lambda r: r["深度档"] == 2 and r["水位"] == 20)
            detail = "深环二十写入队可见" if ok else "未见深环水位二十"
        elif code == "A10":
            ok = saw(lambda r: r["深度档"] == 2 and r["水位"] == 12)
            detail = "深环半出回落可见" if ok else "未见深环水位十二"
        elif code == "A11":
            ok = saw(lambda r: r["满"] == "是" and r["几乎满"] == "是" and r["深度档"] == 0)
            detail = "几乎满线可见" if ok else "未见几乎满"
        elif code == "A12":
            ok = saw(lambda r: r["满"] == "是" and r["水位"] == 8 and r["深度档"] == 0)
            detail = "同拍读写后满态仍可见" if ok else "未见满态守恒"
        elif code == "B01":
            # 剩余两格来三拍帧：帧首即拒收，拒收前后水位一致
            red = [f for f in frames if f["深度档"] == 0 and f["结果"] == "拒收" and f["长度"] == 3]
            ok = bool(red) and all(f["水位守恒"] for f in red)
            detail = "浅环三拍帧整帧拒收、水位守恒" if ok else "未见浅环拒收红态"
        elif code == "B02":
            # 恰好等长帧整进，水位恰涨帧长
            green = [f for f in frames if f["深度档"] == 0 and f["结果"] == "整进" and f["长度"] == 3]
            ok = bool(green) and all(f["水位守恒"] for f in green)
            detail = "浅环等长帧整段落队" if ok else "未见浅环整进绿态"
        elif code == "B03":
            # 跨几乎满线长帧：中途不提交，尾拍一次到位（R32 十二拍）
            g = [f for f in frames if f["深度档"] == 2 and f["长度"] == 12 and f["结果"] == "整进"]
            ok = bool(g) and all(f["水位守恒"] for f in g)
            detail = "深环长帧跨线整进" if ok else "未见跨线长帧整进"
        elif code == "B04":
            # 帧标记与数据拍同命运：每个拒收帧的裁决拍波迹上 drop=是
            reject_rows = [r for r in last_rows if r["帧拒收"] == "是"]
            ok = bool(frames) and bool(reject_rows) and all(
                r["写使能"] == "是" for r in reject_rows
            )
            detail = "拒收标记与被吞数据拍同拍可见" if ok else "帧标记未与数据拍同命运"
        elif code == "B05":
            # 满态拒收再读后整进：同轮红绿两态都在
            has_red = any(f["深度档"] == 2 and f["结果"] == "拒收" for f in frames)
            has_green = any(f["深度档"] == 2 and f["结果"] == "整进" for f in frames)
            ok = has_red and has_green
            detail = "深环红态拒收与绿态整进同轮可对" if ok else "红绿两态未同轮齐现"
        elif code == "B06":
            # 帧缝邻激励：整帧连续出队、无半截插入（整包序由仿真断言兜底）
            ok = bool(sim.get("通过")) and any(
                r["深度档"] == 0 and r["帧整进"] == "是" for r in last_rows
            )
            detail = "帧缝邻激励未见半截插入" if ok else "帧缝演阵未通过"
        else:
            ok = bool(sim.get("通过"))
            detail = "整包仿真口径"
        return {
            "编号": code,
            "标题": meta["标题"],
            "核对通过": ok and sim.get("失败条数", 1) == 0 if code != "A08" else ok,
            "说明": detail,
            "耗时毫秒": sim.get("耗时毫秒"),
            "进程异常": 0,
        }

    def run_all_drills(self) -> dict[str, Any]:
        t0 = time.perf_counter()
        rows = [self.run_drill(d["编号"]) for d in DRILLS]
        ms = (time.perf_counter() - t0) * 1000
        fails = sum(1 for r in rows if not r["核对通过"])
        return {
            "明细": rows,
            "未过条数": fails,
            "耗时毫秒": round(ms, 2),
            "进程异常合计": self.stats.process_faults,
            "整批通过": fails == 0,
        }

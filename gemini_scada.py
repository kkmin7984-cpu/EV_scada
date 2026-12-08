# -*- coding: utf-8 -*-
"""
gemini_scada.py
LS ELECTRIC XGB (XBL-EMTA) 6층 승강기 3D CAD Web SCADA (포트 8001)
- 상단 3단 레이아웃: [1] 3D CAD 디지털 트윈 | [2] 실시간 PLC 상태 & 제어반 | [3] 동작 이력 & SQLite DB
- 하단 스크롤 영역: [4] 실시간 주파수·위치 트렌드 차트 | [5] 도어·제어판단 I/O 진단 패널 | [6] DB 기반 층별 운행 통계 & 예방보전
- 통신 안정화: timeout=2.0, retries=0, 프레임 간 15ms 대기, 오류 시 즉시 소켓 초기화
- 분리 집계: 층별 도착(D10=3) / 외부 물리 호출(P40~P49·M20~M29) / 내부 호출(M11~M16·M30~M35)
- 화면 비우기 분리: 상단 화면 비우기 시 event_logs 원본과 하단 PM 통계는 100% 보존 (log_view_since_id만 갱신)
- 층별 PM 리셋: 선택한 층의 교체 기준 시각(pm_baselines)만 갱신
- 자동 문서화 & CSV 저장: 5분 간격 일일/누적 보고서 및 웹 CSV 저장 모두 docs 폴더에 기록
"""
import csv
import io
import json
import os
import sqlite3
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any
from urllib.parse import parse_qs, urlparse

from pymodbus.client import ModbusTcpClient

try:
    import make_report
except ImportError:
    make_report = None

PORT = 8001
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
GLB_PATH = os.path.join(BASE_DIR, "Elevator_ASM.glb")
DB_PATH = os.path.join(BASE_DIR, "scada_history.db")
DOCS_DIR = os.path.join(BASE_DIR, "docs")
EPOCH_TS = "1970-01-01 00:00:00"

ALLOWED_WRITE_BITS = {17, 18, 19, 20, 21, 22, 80, 82, 83, 84, 85, 86, 87, 88}

BIT_LABELS = {
    17: "1층 호출 (M11)", 18: "2층 호출 (M12)", 19: "3층 호출 (M13)",
    20: "4층 호출 (M14)", 21: "5층 호출 (M15)", 22: "6층 호출 (M16)",
    80: "에러 리셋 (M50)", 82: "문 열림 (M52)", 83: "문 닫힘 (M53)",
    84: "점검 스위치 (M54)", 85: "수동 상승 (M55)", 86: "수동 하강 (M56)",
    87: "수동 열림 (M57)", 88: "수동 닫힘 (M58)",
}

# 외부 물리 버튼(P40~P49 = bits[224..233]) 및 외부 래치(M20~M29 = bits[32..41]) 층 매핑
# ※ EV_s3.xgwx 배선이 '상행 전체(P40~44) → 하행 전체(P45~49)' 순서라면 아래 층 번호만 맞춰 수정하세요.
EXT_BTN_MAP: list[tuple[int, str]] = [
    (1, "P40 1F상"),
    (2, "P41 2F상"),
    (2, "P42 2F하"),
    (3, "P43 3F상"),
    (3, "P44 3F하"),
    (4, "P45 4F상"),
    (4, "P46 4F하"),
    (5, "P47 5F상"),
    (5, "P48 5F하"),
    (6, "P49 6F하"),
]

RUN_TEXT = {0: "대기", 1: "상승 운행", 2: "하강 운행", 3: "도착", 8: "점검 운전", 9: "에러"}
ERR_TEXT = {0: "정상", 1: "비상정지", 2: "운전중 문열림"}

plc_lock = threading.Lock()
db_lock = threading.Lock()

state: dict[str, Any] = {
    "mode": "plc",
    "ip": "192.168.10.233",
    "port": 502,
    "connected": False,
    "error": "",
    "rtt_ms": 0.0,
    "D": {0: 10, 4: 0, 5: 10, 9: 0, 10: 0, 12: 0, 1000: 4000, 1001: 1000, 1005: 0, 1006: 500},
    "bits": [0] * 256,
}

prev_snap: dict[str, Any] = {
    "init": False,
    "connected": None,
    "run_state": None,
    "floor": None,
    "door_open": None,
    "emg": None,
    "err_code": None,
    "ext_raw": [False] * 10,
    "ext_latch": [False] * 10,
    "int_raw": [False] * 6,
    "int_latch": [False] * 6,
}

# 동일 버튼의 입력 비트와 래치 비트가 연달아 감지되어 중복 집계되는 현상 방지(초)
CALL_DEDUP_SEC = 0.8
last_ext_ts: list[float] = [0.0] * 10
last_int_ts: list[float] = [0.0] * 6

sim_pos: float = 10.0
sim_target: int = 10
sim_door: float = 0.0
sim_calls: set[int] = set()
sim_maint: int = 0
sim_holds: set[int] = set()
hold_bits: dict[int, float] = {}


# ==========================================
# SQLite 동작 이력 · 층별 PM 기준점 · 화면 설정 DB
# ==========================================
def init_db():
    with db_lock:
        conn = sqlite3.connect(DB_PATH)
        conn.execute(
            """
            CREATE TABLE IF NOT EXISTS event_logs (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                ts TEXT NOT NULL,
                category TEXT NOT NULL,
                floor TEXT NOT NULL,
                message TEXT NOT NULL,
                freq TEXT NOT NULL
            )
            """
        )
        conn.execute(
            """
            CREATE TABLE IF NOT EXISTS pm_baselines (
                floor TEXT PRIMARY KEY,
                reset_ts TEXT NOT NULL
            )
            """
        )
        conn.execute(
            """
            CREATE TABLE IF NOT EXISTS app_settings (
                key TEXT PRIMARY KEY,
                val TEXT NOT NULL
            )
            """
        )
        for f in range(1, 7):
            conn.execute(
                "INSERT OR IGNORE INTO pm_baselines (floor, reset_ts) VALUES (?, ?)",
                (f"{f}F", EPOCH_TS),
            )
        conn.execute(
            "INSERT OR IGNORE INTO app_settings (key, val) VALUES ('log_view_since_id', '0')"
        )
        conn.commit()
        conn.close()


def _get_log_view_since_id(conn: sqlite3.Connection) -> int:
    row = conn.execute(
        "SELECT val FROM app_settings WHERE key='log_view_since_id'"
    ).fetchone()
    try:
        return int(row[0]) if row else 0
    except (TypeError, ValueError):
        return 0


def _current_floor_str() -> str:
    d0 = int(state["D"].get(0, 10))
    fl = max(1, min(6, round(d0 / 10)))
    return f"{fl}F"


def _current_freq_str() -> str:
    bits = state["bits"]
    moving = bool(bits[0] or bits[1])
    if not moving:
        return "0.0 Hz"
    return f"{int(state['D'].get(1005, 0)) / 100.0:.1f} Hz"


def add_log(category: str, message: str, floor: str | None = None, freq: str | None = None):
    ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    fl = floor if floor is not None else _current_floor_str()
    fr = freq if freq is not None else _current_freq_str()
    with db_lock:
        conn = sqlite3.connect(DB_PATH)
        conn.execute(
            "INSERT INTO event_logs (ts, category, floor, message, freq) VALUES (?, ?, ?, ?, ?)",
            (ts, category, fl, message, fr),
        )
        conn.commit()
        conn.close()


def normalize_floor_key(raw_floor: Any) -> str | None:
    s = str(raw_floor or "").strip().upper()
    if s in {"1", "1F"}:
        return "1F"
    if s in {"2", "2F"}:
        return "2F"
    if s in {"3", "3F"}:
        return "3F"
    if s in {"4", "4F"}:
        return "4F"
    if s in {"5", "5F"}:
        return "5F"
    if s in {"6", "6F"}:
        return "6F"
    return None


def reset_floor_pm(floor_key: str) -> str:
    """원본 event_logs는 유지한 채 선택된 층의 교체 기준 시각(pm_baselines)만 갱신"""
    now_ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    with db_lock:
        conn = sqlite3.connect(DB_PATH)
        conn.execute(
            """
            INSERT INTO pm_baselines (floor, reset_ts) VALUES (?, ?)
            ON CONFLICT(floor) DO UPDATE SET reset_ts = excluded.reset_ts
            """,
            (floor_key, now_ts),
        )
        conn.commit()
        conn.close()
    add_log("시스템", f"{floor_key} 예방보전(PM) 카운터 리셋 (교체 기준: {now_ts})", floor=floor_key, freq="0.0 Hz")
    return now_ts


def clear_log_view() -> int:
    """원본 DB(event_logs)와 층별 PM 통계는 그대로 두고 화면 표시 기준 ID만 현재 최신 ID로 이동"""
    add_log("시스템", "동작 이력 화면 비움 (원본 DB 및 PM 통계 유지)", freq="0.0 Hz")
    with db_lock:
        conn = sqlite3.connect(DB_PATH)
        max_id = conn.execute("SELECT COALESCE(MAX(id), 0) FROM event_logs").fetchone()[0]
        conn.execute(
            """
            INSERT INTO app_settings (key, val) VALUES ('log_view_since_id', ?)
            ON CONFLICT(key) DO UPDATE SET val = excluded.val
            """,
            (str(max_id),),
        )
        conn.commit()
        conn.close()
    return int(max_id)


def restore_log_view():
    """숨겨진 이전 동작 이력을 화면에 다시 모두 표시"""
    with db_lock:
        conn = sqlite3.connect(DB_PATH)
        conn.execute(
            """
            INSERT INTO app_settings (key, val) VALUES ('log_view_since_id', '0')
            ON CONFLICT(key) DO UPDATE SET val = '0'
            """
        )
        conn.commit()
        conn.close()


def query_logs(category: str = "ALL", limit: int = 120) -> dict[str, Any]:
    today_prefix = datetime.now().strftime("%Y-%m-%d") + "%"
    with db_lock:
        conn = sqlite3.connect(DB_PATH)
        conn.row_factory = sqlite3.Row
        since_id = _get_log_view_since_id(conn)

        if category and category != "ALL":
            rows = conn.execute(
                "SELECT id, ts, category, floor, message, freq FROM event_logs WHERE id>? AND category=? ORDER BY id DESC LIMIT ?",
                (since_id, category, limit),
            ).fetchall()
        else:
            rows = conn.execute(
                "SELECT id, ts, category, floor, message, freq FROM event_logs WHERE id>? ORDER BY id DESC LIMIT ?",
                (since_id, limit),
            ).fetchall()

        # 상단 DB 통계 카드는 화면 비우기 여부와 무관하게 원본 DB 전체 기준 유지
        total_count = conn.execute("SELECT COUNT(*) FROM event_logs").fetchone()[0]
        today_runs = conn.execute(
            "SELECT COUNT(*) FROM event_logs WHERE ts LIKE ? AND category='운행' AND message LIKE '%도착 (정위치 완료)%'",
            (today_prefix,),
        ).fetchone()[0]
        error_count = conn.execute(
            "SELECT COUNT(*) FROM event_logs WHERE category='에러'"
        ).fetchone()[0]
        conn.close()

    return {
        "db_file": os.path.basename(DB_PATH),
        "since_id": since_id,
        "total_count": total_count,
        "today_runs": today_runs,
        "error_count": error_count,
        "rows": [dict(r) for r in rows],
    }


def query_stats() -> dict[str, Any]:
    """층별 pm_baselines 교체 기준 시각 이후의 도착 · 외부 물리 호출 · 내부 호출 집계 (원본 DB 기준)"""
    arrivals = {f"{f}F": 0 for f in range(1, 7)}
    ext_calls = {f"{f}F": 0 for f in range(1, 7)}
    int_calls = {f"{f}F": 0 for f in range(1, 7)}
    baselines = {f"{f}F": EPOCH_TS for f in range(1, 7)}

    with db_lock:
        conn = sqlite3.connect(DB_PATH)
        for fl, r_ts in conn.execute("SELECT floor, reset_ts FROM pm_baselines").fetchall():
            if fl in baselines and r_ts:
                baselines[fl] = str(r_ts)

        for f in range(1, 7):
            fl_key = f"{f}F"
            b_ts = baselines[fl_key]

            arr_cnt = conn.execute(
                "SELECT COUNT(*) FROM event_logs WHERE floor=? AND ts>? AND category='운행' AND message LIKE '%도착 (정위치 완료)%'",
                (fl_key, b_ts),
            ).fetchone()[0]

            ext_cnt = conn.execute(
                "SELECT COUNT(*) FROM event_logs WHERE ts>? AND category='제어' AND message LIKE ?",
                (b_ts, f"{f}층 호출 [외부%"),
            ).fetchone()[0]

            int_cnt = conn.execute(
                "SELECT COUNT(*) FROM event_logs WHERE ts>? AND category='제어' AND (message LIKE ? OR message LIKE ?)",
                (b_ts, f"{f}층 호출 [내부%", f"{f}층 호출 (M1%"),
            ).fetchone()[0]

            arrivals[fl_key] = int(arr_cnt)
            ext_calls[fl_key] = int(ext_cnt)
            int_calls[fl_key] = int(int_cnt)

        total_arrivals = sum(arrivals.values())
        total_ext_calls = sum(ext_calls.values())
        total_int_calls = sum(int_calls.values())
        door_cycles = conn.execute(
            "SELECT COUNT(*) FROM event_logs WHERE category='도어' AND message LIKE '%열림%'"
        ).fetchone()[0]
        total_errors = conn.execute(
            "SELECT COUNT(*) FROM event_logs WHERE category='에러'"
        ).fetchone()[0]
        last_err_row = conn.execute(
            "SELECT ts, message FROM event_logs WHERE category='에러' ORDER BY id DESC LIMIT 1"
        ).fetchone()
        conn.close()

    calls = {f"{f}F": ext_calls[f"{f}F"] + int_calls[f"{f}F"] for f in range(1, 7)}
    return {
        "arrivals": arrivals,
        "ext_calls": ext_calls,
        "int_calls": int_calls,
        "calls": calls,
        "baselines": baselines,
        "total_arrivals": int(total_arrivals),
        "total_ext_calls": int(total_ext_calls),
        "total_int_calls": int(total_int_calls),
        "door_cycles": int(door_cycles),
        "total_errors": int(total_errors),
        "last_error_ts": last_err_row[0] if last_err_row else "기록 없음",
        "last_error_msg": last_err_row[1] if last_err_row else "-",
    }


def export_logs_csv() -> bytes:
    with db_lock:
        conn = sqlite3.connect(DB_PATH)
        rows = conn.execute(
            "SELECT id, ts, category, floor, message, freq FROM event_logs ORDER BY id DESC LIMIT 5000"
        ).fetchall()
        conn.close()
    buf = io.StringIO()
    writer = csv.writer(buf)
    writer.writerow(["ID", "동작 시각", "구분", "층", "동작 내용", "주파수"])
    writer.writerows(rows)
    return ("\ufeff" + buf.getvalue()).encode("utf-8")


def track_state_changes():
    conn_now = bool(state["connected"])
    d = state["D"]
    bits = state["bits"]
    d0 = int(d.get(0, 10))
    fl = max(1, min(6, round(d0 / 10)))
    run_st = int(d.get(10, 0))
    err_cd = int(d.get(12, 0))
    door_open = bool(bits[234] or bits[236])
    emg = bool(bits[239])

    # 외부 물리 버튼(P40~P49 = bits[224..233]) 및 외부 래치(M20~M29 = bits[32..41])
    ext_raw = [bool(bits[224 + i]) for i in range(10)]
    ext_latch = [bool(bits[32 + i]) for i in range(10)]
    # 내부 호출 입력(M11~M16 = bits[17..22]) 및 내부 래치(M30~M35 = bits[48..53])
    int_raw = [bool(bits[17 + i]) for i in range(6)]
    int_latch = [bool(bits[48 + i]) for i in range(6)]

    if not prev_snap["init"]:
        prev_snap.update({
            "init": True, "connected": conn_now, "run_state": run_st,
            "floor": fl, "door_open": door_open, "emg": emg, "err_code": err_cd,
            "ext_raw": ext_raw, "ext_latch": ext_latch,
            "int_raw": int_raw, "int_latch": int_latch,
        })
        if conn_now:
            src = "시뮬레이터" if state["mode"] == "sim" else f"PLC({state['ip']})"
            add_log("시스템", f"{src} 연결 완료 — 현재 {fl}F {RUN_TEXT.get(run_st, run_st)}")
        return

    if conn_now != prev_snap["connected"]:
        if conn_now:
            add_log("시스템", f"통신 연결됨 ({state['ip']}:{state['port']})")
        else:
            add_log("에러", f"통신 끊김: {state['error']}")
        prev_snap["connected"] = conn_now

    if not conn_now:
        return

    if run_st != prev_snap["run_state"]:
        old_lbl = RUN_TEXT.get(prev_snap["run_state"], str(prev_snap["run_state"]))
        new_lbl = RUN_TEXT.get(run_st, str(run_st))
        cat = "에러" if run_st == 9 else "운행"
        if run_st == 3:
            add_log("운행", f"{fl}F 도착 (정위치 완료)")
        else:
            add_log(cat, f"상태 변경: {old_lbl} → {new_lbl}")
        prev_snap["run_state"] = run_st

    if fl != prev_snap["floor"]:
        prev_fl = prev_snap["floor"]
        direction = "상승" if fl > prev_fl else "하강"
        add_log("운행", f"층 이동 ({prev_fl}F → {fl}F {direction})")
        prev_snap["floor"] = fl

    if door_open != prev_snap["door_open"]:
        add_log("도어", "도어 열림 완료" if door_open else "도어 닫힘 완료")
        prev_snap["door_open"] = door_open

    if emg != prev_snap["emg"]:
        add_log("에러" if emg else "시스템", "비상정지(P4F) 발생!" if emg else "비상정지(P4F) 해제")
        prev_snap["emg"] = emg

    if err_cd != prev_snap["err_code"]:
        if err_cd != 0:
            add_log("에러", f"에러 발생 (D12={err_cd}: {ERR_TEXT.get(err_cd, '알 수 없음')})")
        else:
            add_log("시스템", "에러 코드 정상 복귀 (D12=0)")
        prev_snap["err_code"] = err_cd

    now_mono = time.monotonic()

    # 1) 외부 물리 버튼(P40~P49) 감지
    prev_ext_raw = prev_snap.get("ext_raw", [False] * 10)
    prev_ext_latch = prev_snap.get("ext_latch", [False] * 10)
    for i in range(10):
        raw_rise = ext_raw[i] and not prev_ext_raw[i]
        latch_rise = ext_latch[i] and not prev_ext_latch[i]
        if (raw_rise or latch_rise) and (now_mono - last_ext_ts[i] >= CALL_DEDUP_SEC):
            btn_fl, btn_lbl = EXT_BTN_MAP[i]
            add_log("제어", f"{btn_fl}층 호출 [외부 {btn_lbl}]", floor=f"{btn_fl}F")
            last_ext_ts[i] = now_mono
    prev_snap["ext_raw"] = ext_raw
    prev_snap["ext_latch"] = ext_latch

    # 2) 내부 호출(M11~M16 · HMI & 웹 SCADA 공통) 감지
    prev_int_raw = prev_snap.get("int_raw", [False] * 6)
    prev_int_latch = prev_snap.get("int_latch", [False] * 6)
    for i in range(6):
        raw_rise = int_raw[i] and not prev_int_raw[i]
        latch_rise = int_latch[i] and not prev_int_latch[i]
        if (raw_rise or latch_rise) and (now_mono - last_int_ts[i] >= CALL_DEDUP_SEC):
            fl_num = i + 1
            add_log("제어", f"{fl_num}층 호출 [내부 M1{fl_num}]", floor=f"{fl_num}F")
            last_int_ts[i] = now_mono
    prev_snap["int_raw"] = int_raw
    prev_snap["int_latch"] = int_latch


# ==========================================
# PLC Modbus TCP 통신 워커 (안정화 버전)
# ==========================================
def _call_mb(fn: Any, *args: Any, **kwargs: Any) -> Any:
    for kw in ("device_id", "slave", "unit"):
        try:
            return fn(*args, **{kw: 1}, **kwargs)
        except TypeError:
            continue
    return fn(*args, **kwargs)


class PlcWorker:
    def __init__(self):
        self.client: ModbusTcpClient | None = None

    def close(self):
        if self.client is not None:
            try:
                self.client.close()
            except Exception:
                pass
            self.client = None

    def ensure_conn(self) -> bool:
        if self.client is None:
            self.client = ModbusTcpClient(
                str(state["ip"]),
                port=int(state["port"]),
                timeout=2.0,
                retries=0,
            )
        if not self.client.connected:
            ok = self.client.connect()
            if not ok:
                state["connected"] = False
                state["error"] = f"PLC 연결 실패 ({state['ip']}:{state['port']})"
                self.close()
                return False
        return True

    def write_bit(self, addr: int, val: int) -> bool:
        if addr not in ALLOWED_WRITE_BITS:
            return False
        if state["mode"] == "sim":
            sim_handle_write(addr, val)
            return True
        with plc_lock:
            if not self.ensure_conn() or self.client is None:
                return False
            try:
                res = _call_mb(self.client.write_coil, addr, bool(val))
                if res.isError():
                    state["error"] = f"FC05 쓰기 오류 (addr={addr})"
                    self.close()
                    return False
                return True
            except Exception as e:
                state["error"] = str(e)
                self.close()
                return False

    def poll_once(self):
        if state["mode"] == "sim":
            sim_step()
            track_state_changes()
            return

        t0 = time.perf_counter()
        with plc_lock:
            if self.ensure_conn() and self.client is not None:
                try:
                    rb = _call_mb(self.client.read_discrete_inputs, 0, count=256)
                    if rb.isError():
                        raise RuntimeError("FC02 읽기 오류")
                    bits = [1 if b else 0 for b in rb.bits[:256]]

                    time.sleep(0.015)

                    rw = _call_mb(self.client.read_input_registers, 0, count=13)
                    if rw.isError():
                        raise RuntimeError("FC04(D0~D12) 읽기 오류")
                    d_map: dict[int, int] = dict(state["D"])
                    for i, v in enumerate(rw.registers):
                        d_map[i] = int(v)

                    time.sleep(0.015)

                    rv = _call_mb(self.client.read_input_registers, 1000, count=7)
                    if rv.isError():
                        raise RuntimeError("FC04(D1000~D1006) 읽기 오류")
                    for i, v in enumerate(rv.registers):
                        d_map[1000 + i] = int(v)

                    state["bits"] = bits
                    state["D"] = d_map
                    state["connected"] = True
                    state["error"] = ""
                    state["rtt_ms"] = round((time.perf_counter() - t0) * 1000, 1)
                except Exception as e:
                    state["connected"] = False
                    state["error"] = str(e)
                    self.close()

        track_state_changes()


worker = PlcWorker()


def sim_handle_write(addr: int, val: int):
    global sim_target, sim_door, sim_maint
    if addr == 84:
        sim_maint = 1 if val else 0
        if sim_maint:
            sim_calls.clear()
        return

    if addr in (82, 83, 85, 86, 87, 88):
        if val:
            sim_holds.add(addr)
        else:
            sim_holds.discard(addr)
        return

    if not val:
        return
    if 17 <= addr <= 22 and not sim_maint:
        fl = addr - 16
        if fl in sim_calls:
            sim_calls.discard(fl)
        else:
            sim_calls.add(fl)
            sim_target = fl * 10
    elif addr == 80:
        state["D"][12] = 0
        if state["D"][10] == 9:
            state["D"][10] = 0


def sim_step():
    global sim_pos, sim_door, sim_target
    bits = [0] * 256
    bits[84] = sim_maint
    for hb in sim_holds:
        bits[hb] = 1

    if sim_maint:
        state["D"][10] = 8
        if 85 in sim_holds and sim_pos < 60.0:
            sim_pos = min(60.0, sim_pos + 0.45)
            sim_target = int(round(sim_pos))
            state["D"][4] = 1
            state["D"][1005] = 500
            bits[0] = 1
        elif 86 in sim_holds and sim_pos > 10.0:
            sim_pos = max(10.0, sim_pos - 0.45)
            sim_target = int(round(sim_pos))
            state["D"][4] = 2
            state["D"][1005] = 500
            bits[1] = 1
        else:
            state["D"][4] = 0
            state["D"][1005] = 500
            bits[7] = 1

        if 87 in sim_holds:
            sim_door = min(1.0, sim_door + 0.2)
            bits[197] = 1
        elif 88 in sim_holds:
            sim_door = max(0.0, sim_door - 0.2)
            bits[196] = 1
    else:
        if 82 in sim_holds:
            sim_door = min(1.0, sim_door + 0.25)
            bits[197] = 1
            bits[13] = 1
            bits[7] = 1
        elif 83 in sim_holds:
            sim_door = max(0.0, sim_door - 0.25)
            bits[196] = 1
            bits[7] = 1
        elif abs(sim_pos - sim_target) > 0.35:
            sim_door = max(0.0, sim_door - 0.2)
            if sim_door <= 0.05:
                dist = abs(sim_target - sim_pos)
                step = 0.8 if sim_target > sim_pos else -0.8
                sim_pos += step
                state["D"][4] = 1 if step > 0 else 2
                state["D"][10] = 1 if step > 0 else 2
                low = dist <= 3.5
                state["D"][1005] = 1000 if low else 4000
                bits[11] = 1 if low else 0
                bits[0 if step > 0 else 1] = 1
                bits[5 if step > 0 else 6] = 1
            else:
                bits[7] = 1
        else:
            sim_pos = float(sim_target)
            fl = int(round(sim_pos / 10.0))
            if fl in sim_calls:
                sim_calls.discard(fl)
                sim_door = 1.0
            state["D"][4] = 0
            state["D"][10] = 3 if sim_door > 0.5 else 0
            state["D"][1005] = 4000
            state["D"][9] = 1 if sim_door > 0.5 else 0
            bits[7] = 1

    state["D"][0] = int(round(sim_pos))
    state["D"][5] = int(sim_target)
    bits[12] = 1 if (state["D"][0] % 10 == 0) else 0
    for f in range(1, 7):
        if abs(sim_pos - f * 10) < 2.2:
            bits[160 + (f - 1) * 2 + 1] = 1
            bits[160 + (f - 1) * 2 + 2] = 1
    for f in sim_calls:
        bits[47 + f] = 1
        bits[63 + f] = 1
    if sim_door > 0.5:
        bits[234] = bits[236] = 1
        bits[14] = 0
    else:
        bits[235] = bits[237] = 1
        bits[14] = 1
    state["bits"] = bits
    state["connected"] = True
    state["error"] = ""
    state["rtt_ms"] = 1.0


def bg_loop():
    while True:
        now = time.time()
        expired = [b for b, ts in list(hold_bits.items()) if now >= ts]
        for b in expired:
            hold_bits.pop(b, None)
            worker.write_bit(b, 0)

        worker.poll_once()

        if state["mode"] == "plc" and not state["connected"]:
            time.sleep(0.80)
        else:
            time.sleep(0.20)


def auto_report_loop(interval_sec: int = 300):
    if make_report is None:
        return
    while True:
        time.sleep(interval_sec)
        try:
            make_report.generate_report()
            make_report.generate_report("")
        except PermissionError:
            pass
        except Exception as e:
            print(f"[자동 보고서 오류] {e}")


# ==========================================
# 웹 SCADA UI (상단 3단 + 하단 스크롤 분석/진단 3패널)
# ==========================================
HTML_PAGE = r"""<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>Gemini 6층 승강기 3D CAD SCADA</title>
<script type="importmap">
{
  "imports": {
    "three": "https://cdn.jsdelivr.net/npm/three@0.169.0/build/three.module.js",
    "three/addons/": "https://cdn.jsdelivr.net/npm/three@0.169.0/examples/jsm/"
  }
}
</script>
<style>
  :root {
    --bg: #0b1120; --panel: #161f33; --panel2: #0f172a; --border: #28354d;
    --text: #f1f5f9; --muted: #94a3b8; --accent: #38bdf8;
    --green: #22c55e; --amber: #f59e0b; --purple: #c084fc; --red: #ef4444;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; font-family: 'Segoe UI', 'Malgun Gothic', sans-serif; }
  body { background: var(--bg); color: var(--text); padding: 12px 12px 28px; }
  header {
    display: flex; flex-wrap: wrap; gap: 10px; align-items: center; justify-content: space-between;
    background: var(--panel); border: 1px solid var(--border); border-radius: 12px;
    padding: 10px 16px; margin-bottom: 12px;
  }
  .title { font-size: 1.08rem; font-weight: 700; display: flex; align-items: center; gap: 8px; }
  .badge { padding: 4px 10px; border-radius: 999px; font-size: 0.76rem; font-weight: 700; }
  .badge.ok { background: #14532d; color: #86efac; }
  .badge.err { background: #7f1d1d; color: #fca5a5; }
  .conn { display: flex; flex-wrap: wrap; gap: 6px; align-items: center; }
  .conn select, .conn input, .conn button {
    background: var(--panel2); color: var(--text); border: 1px solid var(--border);
    border-radius: 7px; padding: 6px 10px; font-size: 0.84rem;
  }
  .conn button { background: #0284c7; border-color: #0284c7; font-weight: 700; cursor: pointer; }

  /* 상단 3단 레이아웃 */
  .grid { display: grid; grid-template-columns: 0.92fr 1.05fr 1.03fr; gap: 12px; align-items: stretch; }
  @media (max-width: 1280px) { .grid { grid-template-columns: 1fr 1fr; } }
  @media (max-width: 860px)  { .grid { grid-template-columns: 1fr; } }

  /* 하단 스크롤 영역 레이아웃 */
  .section-sep {
    display: flex; align-items: center; gap: 10px; margin: 18px 0 12px;
    color: var(--muted); font-size: 0.82rem; font-weight: 700;
  }
  .section-sep::after { content: ""; flex: 1; height: 1px; background: var(--border); }

  .grid-bottom { display: grid; grid-template-columns: 1.2fr 1fr 1fr; gap: 12px; align-items: stretch; }
  @media (max-width: 1280px) { .grid-bottom { grid-template-columns: 1fr 1fr; } }
  @media (max-width: 860px)  { .grid-bottom { grid-template-columns: 1fr; } }

  .card {
    background: var(--panel); border: 1px solid var(--border); border-radius: 12px;
    padding: 13px; display: flex; flex-direction: column; gap: 11px; min-width: 0;
  }
  .card-hd { display: flex; justify-content: space-between; align-items: center; font-weight: 700; color: var(--accent); font-size: 0.94rem; }

  #viewport-wrap {
    position: relative; width: 100%; height: 590px; border-radius: 10px;
    overflow: hidden; border: 1px solid var(--border); background: #0b1120;
  }
  .cam-bar {
    position: absolute; top: 8px; right: 8px; left: 8px; z-index: 5;
    display: flex; gap: 5px; flex-wrap: wrap; justify-content: flex-end;
  }
  .cam-btn {
    background: rgba(15,23,42,0.84); color: #f8fafc; border: 1px solid #475569;
    border-radius: 6px; padding: 4px 8px; font-size: 0.74rem; font-weight: 600; cursor: pointer;
  }
  .cam-btn:hover { background: #0284c7; border-color: #38bdf8; }
  .hud-tag {
    position: absolute; bottom: 8px; left: 8px; z-index: 5;
    background: rgba(15,23,42,0.84); color: #e2e8f0; border: 1px solid #475569;
    border-radius: 6px; padding: 4px 8px; font-size: 0.74rem; font-weight: 600;
  }

  .stat-row { display: grid; grid-template-columns: repeat(3, 1fr); gap: 7px; }
  .stat { background: var(--panel2); border: 1px solid var(--border); border-radius: 8px; padding: 9px; }
  .stat .lbl { font-size: 0.72rem; color: var(--muted); }
  .stat .val { font-size: 1.12rem; font-weight: 800; margin-top: 2px; }

  .sec-lbl { font-size: 0.8rem; color: var(--muted); font-weight: 700; }
  .floor-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 7px; }
  .jog-grid { display: grid; grid-template-columns: repeat(2, 1fr); gap: 7px; }
  .btn {
    background: var(--panel2); color: var(--text); border: 1px solid var(--border);
    border-radius: 8px; padding: 10px 6px; font-size: 0.88rem; font-weight: 700; cursor: pointer;
    transition: 0.12s; user-select: none; touch-action: none;
  }
  .btn:hover:not(:disabled) { border-color: var(--accent); }
  .btn:disabled { opacity: 0.35; cursor: not-allowed; }
  .btn.active { background: #92400e; border-color: var(--amber); color: #fef3c7; }
  .btn.green-on { background: #14532d; border-color: #22c55e; color: #bbf7d0; }
  .btn.red { background: #7f1d1d; border-color: #ef4444; }
  .btn.red:active { background: #b91c1c; }

  .sensor-row { display: grid; grid-template-columns: repeat(6, 1fr); gap: 5px; }
  .sen-cell {
    background: var(--panel2); border: 1px solid var(--border); border-radius: 7px;
    padding: 6px 2px; text-align: center; font-size: 0.72rem;
  }
  .dot { display: inline-block; width: 9px; height: 9px; border-radius: 50%; background: #334155; margin: 2px; flex-shrink: 0; }
  .dot.on { background: var(--green); box-shadow: 0 0 8px var(--green); }
  .dot.amber { background: var(--amber); box-shadow: 0 0 8px var(--amber); }
  .dot.red { background: var(--red); box-shadow: 0 0 8px var(--red); }
  .dot.blue { background: var(--accent); box-shadow: 0 0 8px var(--accent); }

  /* 동작 이력 DB 테이블 */
  .db-toolbar { display: flex; flex-wrap: wrap; gap: 5px; align-items: center; justify-content: space-between; }
  .filter-group { display: flex; gap: 4px; flex-wrap: wrap; }
  .f-btn {
    background: var(--panel2); color: var(--muted); border: 1px solid var(--border);
    border-radius: 6px; padding: 4px 8px; font-size: 0.74rem; font-weight: 700; cursor: pointer;
  }
  .f-btn.on { background: #0284c7; border-color: #38bdf8; color: #fff; }
  .act-btn {
    background: #1e293b; color: #e2e8f0; border: 1px solid #475569;
    border-radius: 6px; padding: 4px 7px; font-size: 0.73rem; font-weight: 700; cursor: pointer;
  }
  .act-btn:hover { border-color: var(--accent); }
  .act-btn.danger { background: #7f1d1d; border-color: #ef4444; }

  .log-table-wrap {
    flex: 1; height: 440px; max-height: 460px; overflow-y: auto;
    background: var(--panel2); border: 1px solid var(--border); border-radius: 8px;
  }
  table.log-tbl { width: 100%; border-collapse: collapse; font-size: 0.76rem; }
  table.log-tbl thead th {
    position: sticky; top: 0; background: #1e293b; color: var(--muted);
    text-align: left; padding: 7px 6px; border-bottom: 1px solid var(--border); font-weight: 700;
  }
  table.log-tbl tbody td { padding: 6px 6px; border-bottom: 1px solid #1e293b; vertical-align: middle; }
  table.log-tbl tbody tr:hover { background: rgba(56, 189, 248, 0.08); }
  .cat-tag { display: inline-block; padding: 2px 6px; border-radius: 4px; font-size: 0.7rem; font-weight: 700; }
  .cat-운행 { background: #0c4a6e; color: #7dd3fc; }
  .cat-제어 { background: #78350f; color: #fcd34d; }
  .cat-도어 { background: #14532d; color: #86efac; }
  .cat-에러 { background: #7f1d1d; color: #fca5a5; }
  .cat-시스템 { background: #334155; color: #cbd5e1; }

  /* 하단 1: 실시간 트렌드 차트 */
  .trend-wrap {
    background: var(--panel2); border: 1px solid var(--border); border-radius: 8px;
    padding: 8px; position: relative;
  }
  #trendCanvas { width: 100%; height: 250px; display: block; }
  .trend-legend { display: flex; gap: 12px; font-size: 0.74rem; color: var(--muted); flex-wrap: wrap; }
  .trend-legend span { display: inline-flex; align-items: center; gap: 5px; }
  .swatch { width: 11px; height: 3px; border-radius: 2px; display: inline-block; }

  /* 하단 2: I/O 진단 매트릭스 */
  .diag-grid { display: grid; grid-template-columns: repeat(2, 1fr); gap: 6px; }
  .diag-item {
    display: flex; align-items: center; justify-content: space-between; gap: 6px;
    background: var(--panel2); border: 1px solid var(--border); border-radius: 7px;
    padding: 6px 8px; font-size: 0.76rem;
  }
  .diag-left { display: flex; align-items: center; gap: 6px; min-width: 0; }
  .diag-addr { font-family: Consolas, monospace; font-size: 0.7rem; color: var(--muted); }
  .vfd-strip { display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; }
  .vfd-chip {
    background: var(--panel2); border: 1px solid var(--border); border-radius: 7px;
    padding: 6px 8px; text-align: center; font-size: 0.74rem; color: var(--muted);
  }
  .vfd-chip b { display: block; color: var(--accent); font-size: 0.92rem; margin-top: 2px; }

  /* 하단 3: 층별 운행 통계 3분할 막대그래프 + 개별 PM 리셋 */
  .bar-list { display: flex; flex-direction: column; gap: 7px; }
  .bar-row { display: grid; grid-template-columns: 30px 1fr 90px 44px; align-items: center; gap: 6px; font-size: 0.78rem; }
  .bar-track {
    height: 22px; background: var(--panel2); border: 1px solid var(--border);
    border-radius: 5px; overflow: hidden; display: flex; flex-direction: column; justify-content: center; gap: 2px; padding: 2px;
  }
  .bar-fill-arr { height: 4px; background: var(--accent); border-radius: 2px; transition: width 0.35s; }
  .bar-fill-ext { height: 4px; background: var(--purple); border-radius: 2px; transition: width 0.35s; }
  .bar-fill-int { height: 4px; background: var(--amber); border-radius: 2px; transition: width 0.35s; }
  .bar-nums { text-align: right; font-family: Consolas, monospace; font-size: 0.71rem; color: var(--muted); }
  .pm-reset-btn {
    background: #1e293b; color: #cbd5e1; border: 1px solid #475569;
    border-radius: 5px; padding: 3px 6px; font-size: 0.68rem; font-weight: 700; cursor: pointer;
  }
  .pm-reset-btn:hover { background: #92400e; border-color: var(--amber); color: #fef3c7; }
  .maint-box {
    background: var(--panel2); border: 1px solid var(--border); border-radius: 8px;
    padding: 8px 10px; font-size: 0.76rem; color: var(--muted); display: flex; justify-content: space-between; gap: 8px;
  }

  .emg-banner {
    display: none; background: #991b1b; color: #fff; text-align: center;
    font-weight: 800; padding: 8px; border-radius: 8px; margin-bottom: 10px; animation: blink 0.8s infinite;
  }
  @keyframes blink { 50% { opacity: 0.4; } }
</style>
</head>
<body>
<header>
  <div class="title">
    <span>Gemini 6층 승강기 3D CAD SCADA (EV_s3)</span>
    <span id="connBadge" class="badge err">연결 대기</span>
    <span id="rttBadge" class="badge" style="background:#1e293b;color:#38bdf8;">0 ms</span>
  </div>
  <div class="conn">
    <select id="modeSel">
      <option value="plc">실제 PLC (Modbus TCP)</option>
      <option value="sim">시뮬레이터 모드</option>
    </select>
    <input id="ipIn" value="192.168.10.233" style="width:128px" />
    <input id="portIn" value="502" style="width:60px" />
    <button onclick="applyConfig()">적용</button>
  </div>
</header>

<div id="emgBanner" class="emg-banner">비상정지(P4F) 작동 중! 현장 스위치 해제 후 에러 리셋을 누르세요.</div>

<!-- ================= 상단 3단 영역 ================= -->
<div class="grid">
  <!-- 1열: 3D CAD 디지털 트윈 -->
  <div class="card">
    <div class="card-hd">
      <span>3D CAD 디지털 트윈</span>
      <span id="d0Text">D0: 10 (1F)</span>
    </div>
    <div id="viewport-wrap">
      <div id="glbStatus" class="hud-tag">GLB 로딩 중...</div>
      <div class="cam-bar">
        <button class="cam-btn" onclick="setCam('front')">정면(CAD)</button>
        <button class="cam-btn" onclick="setCam('back')">후면(제어반)</button>
        <button class="cam-btn" onclick="setCam('quarter')">쿼터뷰</button>
        <button class="cam-btn" onclick="setCam('side')">측면</button>
        <button class="cam-btn" id="themeBtn" onclick="toggleTheme()">CAD 밝은뷰</button>
      </div>
    </div>
  </div>

  <!-- 2열: 실시간 PLC 상태 & 제어반 -->
  <div class="card">
    <div class="card-hd">
      <span>실시간 PLC 상태 & 제어반</span>
      <span id="errText" style="font-size:0.76rem;color:#fca5a5;"></span>
    </div>
    <div class="stat-row">
      <div class="stat"><div class="lbl">현재 층 (D0)</div><div class="val" id="stFloor">1F</div></div>
      <div class="stat"><div class="lbl">운전 상태 (D10)</div><div class="val" id="stRun">대기</div></div>
      <div class="stat"><div class="lbl">인버터 지령 (D1005)</div><div class="val" id="stFreq">0.0 Hz</div></div>
    </div>

    <div class="sec-lbl">카 내부 층 호출 (M11 ~ M16)</div>
    <div class="floor-grid" id="floorBtns"></div>

    <div class="sec-lbl">도어 & 리셋 제어 (문 버튼은 누르는 동안 초록 점등)</div>
    <div class="floor-grid">
      <button class="btn" id="btnDoorOpen" data-hold="82">문 열림 (M52)</button>
      <button class="btn" id="btnDoorClose" data-hold="83">문 닫힘 (M53)</button>
      <button class="btn red" onclick="pulseBit(80)">에러 리셋 (M50)</button>
    </div>

    <div class="sec-lbl">점검 스위치 (클릭 토글) & 수동 인칭 (누르는 동안 동작)</div>
    <button class="btn" id="maintBtn" onclick="toggleBit(84)">점검 모드 OFF (M54)</button>
    <div class="jog-grid">
      <button class="btn maint-only" data-hold="85">▲ 수동 상승 (M55)</button>
      <button class="btn maint-only" data-hold="86">▼ 수동 하강 (M56)</button>
      <button class="btn maint-only" data-hold="87">◀▶ 수동 열림 (M57)</button>
      <button class="btn maint-only" data-hold="88">▶◀ 수동 닫힘 (M58)</button>
    </div>

    <div class="sec-lbl">층별 포토센서 (P01 ~ P0C)</div>
    <div class="sensor-row" id="sensorGrid"></div>
  </div>

  <!-- 3열: 동작 이력 & 데이터베이스 -->
  <div class="card">
    <div class="card-hd">
      <span>동작 이력 & 데이터베이스</span>
      <span id="dbFileLbl" style="font-size:0.74rem;color:var(--muted);">scada_history.db</span>
    </div>

    <div class="stat-row">
      <div class="stat"><div class="lbl">전체 DB 기록</div><div class="val" id="dbTotal">0건</div></div>
      <div class="stat"><div class="lbl">오늘 도착 운행</div><div class="val" id="dbRuns" style="color:var(--green);">0회</div></div>
      <div class="stat"><div class="lbl">에러/비상 이력</div><div class="val" id="dbErrs" style="color:var(--red);">0건</div></div>
    </div>

    <div class="db-toolbar">
      <div class="filter-group" id="filterBtns">
        <button class="f-btn on" data-cat="ALL">전체</button>
        <button class="f-btn" data-cat="운행">운행</button>
        <button class="f-btn" data-cat="제어">제어</button>
        <button class="f-btn" data-cat="도어">도어</button>
        <button class="f-btn" data-cat="에러">에러</button>
      </div>
      <div style="display:flex;gap:4px;flex-wrap:wrap;">
        <button class="act-btn" onclick="downloadCsv()">CSV 저장 (docs)</button>
        <button class="act-btn" onclick="restoreDbLogs()">전체 보기</button>
        <button class="act-btn danger" onclick="clearDbLogs()">화면 비우기</button>
      </div>
    </div>

    <div class="log-table-wrap">
      <table class="log-tbl">
        <thead>
          <tr>
            <th style="width:118px;">동작 시각</th>
            <th style="width:46px;">구분</th>
            <th style="width:34px;">층</th>
            <th>동작 내용</th>
            <th style="width:54px;">주파수</th>
          </tr>
        </thead>
        <tbody id="logTbody">
          <tr><td colspan="5" style="text-align:center;color:var(--muted);padding:20px;">기록을 불러오는 중...</td></tr>
        </tbody>
      </table>
    </div>
  </div>
</div>

<!-- ================= 하단 스크롤 분석 · 진단 영역 ================= -->
<div class="section-sep">실시간 트렌드 · I/O 정밀 진단 · 설비 가동 통계</div>

<div class="grid-bottom">
  <!-- 하단 1: 실시간 주파수 · 위치 트렌드 차트 -->
  <div class="card">
    <div class="card-hd">
      <span>실시간 주파수 · 위치 트렌드 (최근 60초)</span>
      <span id="trendNow" style="font-size:0.76rem;color:var(--muted);">0.0 Hz · 1.0F</span>
    </div>
    <div class="trend-legend">
      <span><i class="swatch" style="background:#38bdf8;"></i>지령 주파수 (좌축 0~45 Hz)</span>
      <span><i class="swatch" style="background:#22c55e;"></i>카 위치 (우축 1F~6F)</span>
    </div>
    <div class="trend-wrap">
      <canvas id="trendCanvas"></canvas>
    </div>
    <div class="vfd-strip">
      <div class="vfd-chip">고속 설정 (D1000)<b id="vfdHi">40.0 Hz</b></div>
      <div class="vfd-chip">저속 설정 (D1001)<b id="vfdLo">10.0 Hz</b></div>
      <div class="vfd-chip">점검 설정 (D1006)<b id="vfdMaint">5.0 Hz</b></div>
    </div>
  </div>

  <!-- 하단 2: 도어 · 안전 I/O 및 PLC 제어 판단 진단 -->
  <div class="card">
    <div class="card-hd">
      <span>도어 · 안전 I/O 및 제어 판단 진단</span>
      <span style="font-size:0.74rem;color:var(--muted);">M + P00_P_MIRROR</span>
    </div>
    <div class="sec-lbl">도어 솔밸브 · 리드스위치 · 안전 입력</div>
    <div class="diag-grid" id="doorIoGrid"></div>
    <div class="sec-lbl">인버터 지령 · PLC 제어 판단 비트</div>
    <div class="diag-grid" id="logicBitGrid"></div>
  </div>

  <!-- 하단 3: DB 기반 층별 운행 통계 & 예방보전 카운터 (층별 개별 PM 리셋 지원) -->
  <div class="card">
    <div class="card-hd">
      <span>층별 운행 통계 & 예방보전 카운터</span>
      <span style="font-size:0.74rem;color:var(--muted);">pm_baselines 기준 집계</span>
    </div>
    <div class="stat-row">
      <div class="stat"><div class="lbl">유효 도착 합계</div><div class="val" id="pmArr" style="color:var(--accent);">0회</div></div>
      <div class="stat"><div class="lbl">도어 누적 개폐</div><div class="val" id="pmDoor" style="color:var(--green);">0회</div></div>
      <div class="stat"><div class="lbl">누적 에러/비상</div><div class="val" id="pmErr" style="color:var(--red);">0건</div></div>
    </div>
    <div class="trend-legend">
      <span><i class="swatch" style="background:#38bdf8;"></i>도착</span>
      <span><i class="swatch" style="background:#c084fc;"></i>외부 물리(P40~49)</span>
      <span><i class="swatch" style="background:#f59e0b;"></i>내부(M11~16)</span>
    </div>
    <div class="bar-list" id="floorBarList"></div>
    <div class="maint-box">
      <span id="pmBaseInfo">층별 교체 기준: 전체 이력</span>
      <strong id="pmLastErr" style="color:var(--text);font-family:Consolas,monospace;">기록 없음</strong>
    </div>
  </div>
</div>

<script type="module">
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

const wrap = document.getElementById('viewport-wrap');
const scene = new THREE.Scene();
let cadTheme = false;
scene.background = new THREE.Color(0x0b1120);

const camera = new THREE.PerspectiveCamera(36, wrap.clientWidth / wrap.clientHeight, 0.05, 50);
camera.position.set(0.08, 1.22, 4.15);

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setSize(wrap.clientWidth, wrap.clientHeight);
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
wrap.appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0.04, 1.18, 0);
controls.enableDamping = true;

scene.add(new THREE.AmbientLight(0xffffff, 1.35));
const dir1 = new THREE.DirectionalLight(0xffffff, 1.1);
dir1.position.set(3, 5, 4);
scene.add(dir1);
const dir2 = new THREE.DirectionalLight(0xe2e8f0, 0.7);
dir2.position.set(-3, 2, -4);
scene.add(dir2);

const edgeLines = [];
const parts = { car: null, doorL: null, doorR: null, emg: null, sensors: {}, buttons: {} };
const FLOOR_Y_MIN = 0.50;
const FLOOR_Y_MAX = 1.80;
let targetCarY = FLOOR_Y_MIN;
let targetDoorOpen = 0.0;

const loader = new GLTFLoader();
loader.load('/Elevator_ASM.glb?v=' + Date.now(), (gltf) => {
  const root = gltf.scene;
  const edgeMat = new THREE.LineBasicMaterial({ color: 0x111827, transparent: true, opacity: 0.85 });

  root.traverse((obj) => {
    if (obj.name === 'Car_Body_Assembly') parts.car = obj;
    if (obj.name === 'Car_Door_L') parts.doorL = obj;
    if (obj.name === 'Car_Door_R') parts.doorR = obj;
    if (obj.name === '107_EMG_Button') parts.emg = obj;
    if (obj.name.startsWith('BUP-30_Sensor_')) parts.sensors[obj.name] = obj;
    if (obj.name.startsWith('106_Button_')) parts.buttons[obj.name] = obj;

    if (obj.isMesh && obj.geometry) {
      if (obj.material) obj.material = obj.material.clone();
      const edges = new THREE.EdgesGeometry(obj.geometry, 25);
      const line = new THREE.LineSegments(edges, edgeMat);
      line.visible = cadTheme;
      obj.add(line);
      edgeLines.push(line);
    }
  });
  scene.add(root);
  document.getElementById('glbStatus').textContent = 'CAD 모델 로드 완료 (Elevator_ASM.glb)';
}, undefined, (err) => {
  document.getElementById('glbStatus').textContent = 'GLB 로드 실패 — make_elevator_glb.py를 먼저 실행하세요';
  console.error(err);
});

window.setCam = (view) => {
  controls.target.set(0.04, 1.18, 0);
  if (view === 'front')   camera.position.set(0.08, 1.22, 4.15);
  if (view === 'back')    camera.position.set(0.0,  1.25, -4.15);
  if (view === 'quarter') camera.position.set(2.4,  1.78, 2.95);
  if (view === 'side')    camera.position.set(3.8,  1.20, 0.2);
  controls.update();
};

window.toggleTheme = () => {
  cadTheme = !cadTheme;
  scene.background = new THREE.Color(cadTheme ? 0xf2f4f7 : 0x0b1120);
  edgeLines.forEach(l => { l.visible = cadTheme; });
  document.getElementById('themeBtn').textContent = cadTheme ? 'SCADA 다크' : 'CAD 밝은뷰';
};

const fbWrap = document.getElementById('floorBtns');
for (let f = 6; f >= 1; f--) {
  const b = document.createElement('button');
  b.className = 'btn';
  b.id = `fbtn_${f}`;
  b.textContent = `${f}층 호출`;
  b.onclick = () => pulseBit(16 + f);
  fbWrap.appendChild(b);
}
const sgWrap = document.getElementById('sensorGrid');
for (let f = 1; f <= 6; f++) {
  sgWrap.innerHTML += `<div class="sen-cell"><div>${f}F</div><span class="dot" id="s_${f}_Lo"></span><span class="dot" id="s_${f}_Hi"></span></div>`;
}

// 하단 2: 도어·안전 I/O 및 PLC 제어 판단 진단 항목 정의
const DOOR_IO_ITEMS = [
  { bit: 197, label: '열림 솔밸브', addr: 'P25', cls: 'amber' },
  { bit: 196, label: '닫힘 솔밸브', addr: 'P24', cls: 'amber' },
  { bit: 234, label: '좌문 열림',   addr: 'P4A', cls: 'on' },
  { bit: 235, label: '좌문 닫힘',   addr: 'P4B', cls: 'on' },
  { bit: 236, label: '우문 열림',   addr: 'P4C', cls: 'on' },
  { bit: 237, label: '우문 닫힘',   addr: 'P4D', cls: 'on' },
  { bit: 238, label: '물체 감지',   addr: 'P4E', cls: 'red' },
  { bit: 239, label: '비상 정지',   addr: 'P4F', cls: 'red' },
];
const LOGIC_BIT_ITEMS = [
  { bit: 0,  label: '인버터 상승', addr: 'M00', cls: 'blue' },
  { bit: 1,  label: '인버터 하강', addr: 'M01', cls: 'blue' },
  { bit: 7,  label: '인버터 정지', addr: 'M07', cls: 'amber' },
  { bit: 11, label: '저속 감속',   addr: 'M0B', cls: 'amber' },
  { bit: 12, label: '정위치 확인', addr: 'M0C', cls: 'on' },
  { bit: 14, label: '문닫힘 확인', addr: 'M0E', cls: 'on' },
  { bit: 13, label: '문열림 유지', addr: 'M0D', cls: 'amber' },
  { bit: 5,  label: '상방 요청',   addr: 'M05', cls: 'blue' },
  { bit: 6,  label: '하방 요청',   addr: 'M06', cls: 'blue' },
  { bit: 8,  label: '현재층 요청', addr: 'M08', cls: 'on' },
];
function buildDiagGrid(containerId, items) {
  const el = document.getElementById(containerId);
  el.innerHTML = items.map(it => `
    <div class="diag-item">
      <div class="diag-left"><span class="dot" id="diag_${it.bit}"></span><span>${it.label}</span></div>
      <span class="diag-addr">${it.addr}</span>
    </div>
  `).join('');
}
buildDiagGrid('doorIoGrid', DOOR_IO_ITEMS);
buildDiagGrid('logicBitGrid', LOGIC_BIT_ITEMS);

// 하단 3: 6F~1F 층별 통계 3분할 막대 + 개별 PM 리셋 버튼 초기화
const barList = document.getElementById('floorBarList');
for (let f = 6; f >= 1; f--) {
  barList.innerHTML += `
    <div class="bar-row" id="pm_row_${f}F" title="교체 기준 시각: 전체">
      <strong>${f}F</strong>
      <div class="bar-track">
        <div class="bar-fill-arr" id="bar_arr_${f}F" style="width:0%"></div>
        <div class="bar-fill-ext" id="bar_ext_${f}F" style="width:0%"></div>
        <div class="bar-fill-int" id="bar_int_${f}F" style="width:0%"></div>
      </div>
      <span class="bar-nums" id="bar_txt_${f}F">0 / 0 / 0</span>
      <button class="pm-reset-btn" onclick="resetFloorPm('${f}F')">리셋</button>
    </div>`;
}

// 하단 1: 실시간 트렌드 차트 (최근 60초, 180ms 샘플링 ≈ 320포인트)
const trendCanvas = document.getElementById('trendCanvas');
const trendCtx = trendCanvas.getContext('2d');
const MAX_POINTS = 320;
const trendBuf = [];

function drawTrend() {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = trendCanvas.clientWidth || 400;
  const h = trendCanvas.clientHeight || 250;
  if (trendCanvas.width !== Math.floor(w * dpr) || trendCanvas.height !== Math.floor(h * dpr)) {
    trendCanvas.width = Math.floor(w * dpr);
    trendCanvas.height = Math.floor(h * dpr);
  }
  const ctx = trendCtx;
  ctx.save();
  ctx.scale(dpr, dpr);
  ctx.clearRect(0, 0, w, h);

  const padL = 38, padR = 32, padT = 14, padB = 22;
  const pw = w - padL - padR;
  const ph = h - padT - padB;

  ctx.strokeStyle = '#1e293b';
  ctx.lineWidth = 1;
  ctx.font = '10px Consolas, monospace';
  for (let i = 0; i <= 5; i++) {
    const y = padT + ph - (i / 5) * ph;
    ctx.beginPath();
    ctx.moveTo(padL, y);
    ctx.lineTo(padL + pw, y);
    ctx.stroke();

    ctx.fillStyle = '#38bdf8';
    ctx.textAlign = 'right';
    ctx.fillText(`${i * 9}Hz`, padL - 5, y + 3);

    ctx.fillStyle = '#22c55e';
    ctx.textAlign = 'left';
    ctx.fillText(`${i + 1}F`, padL + pw + 5, y + 3);
  }

  ctx.fillStyle = '#64748b';
  ctx.textAlign = 'left';
  ctx.fillText('-60s', padL, h - 6);
  ctx.textAlign = 'right';
  ctx.fillText('NOW', padL + pw, h - 6);

  if (trendBuf.length >= 2) {
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 2;
    ctx.beginPath();
    trendBuf.forEach((pt, idx) => {
      const x = padL + (idx / (MAX_POINTS - 1)) * pw;
      const y = padT + ph - (Math.max(0, Math.min(45, pt.hz)) / 45) * ph;
      if (idx === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();

    ctx.strokeStyle = '#22c55e';
    ctx.lineWidth = 2;
    ctx.beginPath();
    trendBuf.forEach((pt, idx) => {
      const x = padL + (idx / (MAX_POINTS - 1)) * pw;
      const y = padT + ph - ((Math.max(1, Math.min(6, pt.floor)) - 1) / 5) * ph;
      if (idx === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
  }
  ctx.restore();
}

window.applyConfig = async () => {
  await fetch('/api/config', {
    method: 'POST', headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({
      mode: document.getElementById('modeSel').value,
      ip: document.getElementById('ipIn').value.trim(),
      port: parseInt(document.getElementById('portIn').value, 10) || 502
    })
  });
  pollLogs();
  pollStats();
};

window.pulseBit = async (bit) => {
  await fetch('/api/pulse', { method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify({ bit }) });
  pollLogs();
  pollStats();
};

window.toggleBit = async (bit) => {
  await fetch('/api/toggle', { method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify({ bit }) });
  pollLogs();
};

document.querySelectorAll('[data-hold]').forEach(btn => {
  const bit = parseInt(btn.dataset.hold, 10);
  let timer = null;
  const start = (ev) => {
    ev.preventDefault();
    if (timer || btn.disabled) return;
    btn.classList.add('green-on');
    const send = () => fetch('/api/hold', {
      method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({ bit, val: 1 })
    });
    send();
    timer = setInterval(send, 250);
  };
  const stop = () => {
    if (!timer) return;
    clearInterval(timer);
    timer = null;
    btn.classList.remove('green-on');
    fetch('/api/hold', {
      method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({ bit, val: 0 })
    });
  };
  btn.addEventListener('pointerdown', start);
  btn.addEventListener('pointerup', stop);
  btn.addEventListener('pointerleave', stop);
  btn.addEventListener('pointercancel', stop);
  btn.addEventListener('contextmenu', ev => ev.preventDefault());
});

let currentCat = 'ALL';
document.querySelectorAll('#filterBtns .f-btn').forEach(btn => {
  btn.onclick = () => {
    document.querySelectorAll('#filterBtns .f-btn').forEach(x => x.classList.remove('on'));
    btn.classList.add('on');
    currentCat = btn.dataset.cat;
    pollLogs();
  };
});

window.resetFloorPm = async (floorKey) => {
  if (!confirm(`${floorKey} 부품 교체 완료 처리하고 ${floorKey} 예방보전 카운터만 0으로 리셋할까요?\n(원본 동작 이력은 삭제되지 않고 보존됩니다.)`)) return;
  try {
    const r = await fetch('/api/pm/reset', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({ floor: floorKey })
    });
    const res = await r.json();
    if (res.ok) {
      pollLogs();
      pollStats();
    } else {
      alert(res.error || 'PM 리셋 실패');
    }
  } catch (e) {
    alert('서버와 통신할 수 없습니다.');
  }
};

window.downloadCsv = async () => {
  try {
    const r = await fetch('/api/logs/csv', { method: 'POST' });
    const res = await r.json();
    if (res.ok) {
      alert(`docs 폴더에 저장 완료!\n파일명: ${res.filename}`);
    } else {
      alert('CSV 저장 중 오류가 발생했습니다.');
    }
  } catch (e) {
    alert('서버와 통신할 수 없습니다.');
  }
};

window.clearDbLogs = async () => {
  if (!confirm('동작 이력 화면만 비울까요?\n(원본 DB 기록과 하단 층별 예방보전 카운터는 삭제되지 않고 그대로 유지됩니다.)')) return;
  await fetch('/api/logs/clear', { method: 'POST' });
  pollLogs();
  pollStats();
};

window.restoreDbLogs = async () => {
  await fetch('/api/logs/restore', { method: 'POST' });
  pollLogs();
};

async function pollLogs() {
  try {
    const r = await fetch(`/api/logs?cat=${encodeURIComponent(currentCat)}&limit=100`);
    const data = await r.json();
    document.getElementById('dbFileLbl').textContent = data.db_file;
    document.getElementById('dbTotal').textContent = `${data.total_count}건`;
    document.getElementById('dbRuns').textContent = `${data.today_runs}회`;
    document.getElementById('dbErrs').textContent = `${data.error_count}건`;

    const tbody = document.getElementById('logTbody');
    if (!data.rows || data.rows.length === 0) {
      const emptyMsg = (data.since_id > 0 && data.total_count > 0)
        ? `화면을 비웠습니다. 새 동작부터 표시됩니다. (원본 DB ${data.total_count}건 보존 중)`
        : '기록된 이력이 없습니다.';
      tbody.innerHTML = `<tr><td colspan="5" style="text-align:center;color:var(--muted);padding:20px;">${emptyMsg}</td></tr>`;
      return;
    }
    tbody.innerHTML = data.rows.map(row => {
      const shortTs = row.ts.slice(5);
      return `<tr>
        <td style="color:var(--muted);font-family:Consolas,monospace;">${shortTs}</td>
        <td><span class="cat-tag cat-${row.category}">${row.category}</span></td>
        <td style="font-weight:700;">${row.floor}</td>
        <td>${row.message}</td>
        <td style="color:var(--accent);font-family:Consolas,monospace;">${row.freq}</td>
      </tr>`;
    }).join('');
  } catch (e) {
    console.error('[pollLogs 오류]', e);
  }
}

async function pollStats() {
  try {
    const r = await fetch('/api/stats');
    const s = await r.json();
    document.getElementById('pmArr').textContent = `${s.total_arrivals}회`;
    document.getElementById('pmDoor').textContent = `${s.door_cycles}회`;
    document.getElementById('pmErr').textContent = `${s.total_errors}건`;
    document.getElementById('pmLastErr').textContent = s.last_error_ts;

    const baselines = s.baselines || {};
    const customFloors = [];
    const maxVal = Math.max(
      1,
      ...Object.values(s.arrivals || {}),
      ...Object.values(s.ext_calls || {}),
      ...Object.values(s.int_calls || {})
    );
    for (let f = 1; f <= 6; f++) {
      const key = `${f}F`;
      const a = (s.arrivals && s.arrivals[key]) || 0;
      const e = (s.ext_calls && s.ext_calls[key]) || 0;
      const i = (s.int_calls && s.int_calls[key]) || 0;
      document.getElementById(`bar_arr_${key}`).style.width = `${(a / maxVal) * 100}%`;
      document.getElementById(`bar_ext_${key}`).style.width = `${(e / maxVal) * 100}%`;
      document.getElementById(`bar_int_${key}`).style.width = `${(i / maxVal) * 100}%`;
      document.getElementById(`bar_txt_${key}`).textContent = `${a} / ${e} / ${i}`;

      const bTs = baselines[key] || '1970-01-01 00:00:00';
      const isReset = !bTs.startsWith('1970-01-01');
      const rowEl = document.getElementById(`pm_row_${key}`);
      if (rowEl) {
        rowEl.title = isReset ? `${key} 교체 기준: ${bTs}` : `${key} 교체 기준: 전체 이력`;
      }
      if (isReset) {
        customFloors.push(`${key}(${bTs.slice(11, 16)})`);
      }
    }
    document.getElementById('pmBaseInfo').textContent =
      customFloors.length > 0 ? `기준 갱신: ${customFloors.join(', ')}` : '층별 교체 기준: 전체 이력';
  } catch (e) {
    console.error('[pollStats 오류]', e);
  }
}

const RUN_MAP = { 0: '대기', 1: '상승 운행', 2: '하강 운행', 3: '도착', 8: '점검 운전', 9: '에러' };

async function pollState() {
  try {
    const r = await fetch('/api/state');
    const st = await r.json();
    const badge = document.getElementById('connBadge');
    badge.className = 'badge ' + (st.connected ? 'ok' : 'err');
    badge.textContent = st.connected ? (st.mode === 'sim' ? '시뮬레이터 실행중' : `PLC 연결됨 (${st.ip})`) : '연결 끊김';
    document.getElementById('rttBadge').textContent = `${st.rtt_ms} ms`;
    document.getElementById('errText').textContent = st.error || '';

    const bits = st.bits || [];
    const d0 = Number(st.D?.['0'] ?? 10);
    const fl = Math.max(1, Math.min(6, Math.round(d0 / 10)));
    document.getElementById('d0Text').textContent = `D0: ${d0} (${fl}F)`;
    document.getElementById('stFloor').textContent = `${fl}F`;
    document.getElementById('stRun').textContent = RUN_MAP[st.D?.['10']] || `코드 ${st.D?.['10']}`;

    const moving = !!(bits[0] || bits[1]);
    const liveHz = moving ? (Number(st.D?.['1005'] || 0) / 100) : 0.0;
    document.getElementById('stFreq').textContent = `${liveHz.toFixed(1)} Hz`;

    document.getElementById('vfdHi').textContent = `${(Number(st.D?.['1000'] ?? 4000) / 100).toFixed(1)} Hz`;
    document.getElementById('vfdLo').textContent = `${(Number(st.D?.['1001'] ?? 1000) / 100).toFixed(1)} Hz`;
    document.getElementById('vfdMaint').textContent = `${(Number(st.D?.['1006'] ?? 500) / 100).toFixed(1)} Hz`;

    const floorFloat = Math.max(1.0, Math.min(6.0, d0 / 10.0));
    trendBuf.push({ hz: liveHz, floor: floorFloat });
    if (trendBuf.length > MAX_POINTS) trendBuf.shift();
    document.getElementById('trendNow').textContent = `${liveHz.toFixed(1)} Hz · ${floorFloat.toFixed(1)}F`;
    drawTrend();

    [...DOOR_IO_ITEMS, ...LOGIC_BIT_ITEMS].forEach(it => {
      const dot = document.getElementById(`diag_${it.bit}`);
      if (dot) dot.className = 'dot' + (bits[it.bit] ? ` ${it.cls}` : '');
    });

    const clampedD0 = Math.max(10, Math.min(60, d0));
    targetCarY = FLOOR_Y_MIN + ((clampedD0 - 10) / 50) * (FLOOR_Y_MAX - FLOOR_Y_MIN);
    targetDoorOpen = (bits[234] || bits[236] || bits[197] || Number(st.D?.['9']) === 1) ? 1.0 : 0.0;

    for (let f = 1; f <= 6; f++) {
      const lo = !!bits[160 + (f - 1) * 2 + 1];
      const hi = !!bits[160 + (f - 1) * 2 + 2];
      document.getElementById(`s_${f}_Lo`).className = 'dot' + (lo ? ' on' : '');
      document.getElementById(`s_${f}_Hi`).className = 'dot' + (hi ? ' on' : '');
      const mLo = parts.sensors[`BUP-30_Sensor_${f}F_Lo`];
      const mHi = parts.sensors[`BUP-30_Sensor_${f}F_Hi`];
      if (mLo?.material) mLo.material.emissive.setHex(lo ? 0x00ff66 : 0x000000);
      if (mHi?.material) mHi.material.emissive.setHex(hi ? 0x00ff66 : 0x000000);
    }

    for (let f = 1; f <= 6; f++) {
      const active = !!bits[47 + f] || !!bits[63 + f];
      const el = document.getElementById(`fbtn_${f}`);
      if (el) el.classList.toggle('active', active);
      const bMesh = parts.buttons[`106_Button_${f}F`];
      if (bMesh?.material) bMesh.material.emissive.setHex(active ? 0xd97706 : 0x000000);
    }

    const maintOn = !!bits[84];
    const mBtn = document.getElementById('maintBtn');
    mBtn.classList.toggle('active', maintOn);
    mBtn.textContent = maintOn ? '점검 모드 ON — 다시 누르면 해제 (M54)' : '점검 모드 OFF (M54)';
    document.querySelectorAll('.maint-only').forEach(b => { b.disabled = !maintOn; });

    const emg = !!bits[239];
    document.getElementById('emgBanner').style.display = emg ? 'block' : 'none';
    if (parts.emg?.material) {
      parts.emg.material.emissive.setHex(emg && (Math.floor(Date.now() / 300) % 2 === 0) ? 0xff1111 : 0x000000);
    }
  } catch (e) {
    console.error('[pollState 오류]', e);
  }
}
setInterval(pollState, 180);
setInterval(pollLogs, 1200);
setInterval(pollStats, 2000);
pollState();
pollLogs();
pollStats();

function animate() {
  requestAnimationFrame(animate);
  if (parts.car) {
    parts.car.position.y += (targetCarY - parts.car.position.y) * 0.18;
  }
  if (parts.doorL && parts.doorR) {
    const lx = -0.058 - targetDoorOpen * 0.085;
    const rx =  0.058 + targetDoorOpen * 0.085;
    parts.doorL.position.x += (lx - parts.doorL.position.x) * 0.2;
    parts.doorR.position.x += (rx - parts.doorR.position.x) * 0.2;
  }
  controls.update();
  renderer.render(scene, camera);
}
animate();

window.addEventListener('resize', () => {
  camera.aspect = wrap.clientWidth / wrap.clientHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(wrap.clientWidth, wrap.clientHeight);
  drawTrend();
});
</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, format: str, *args: Any) -> None:
        pass

    def _send(self, code: int, ctype: str, data: bytes, extra_headers: dict[str, str] | None = None):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        if extra_headers:
            for k, v in extra_headers.items():
                self.send_header(k, v)
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        parsed = urlparse(self.path)
        path = parsed.path
        if path == "/":
            self._send(200, "text/html; charset=utf-8", HTML_PAGE.encode("utf-8"))
        elif path == "/api/state":
            d_dict: dict[int, int] = state["D"]
            payload = json.dumps({
                "mode": state["mode"],
                "ip": state["ip"],
                "port": state["port"],
                "connected": state["connected"],
                "error": state["error"],
                "rtt_ms": state["rtt_ms"],
                "D": {str(k): v for k, v in d_dict.items()},
                "bits": state["bits"],
            }).encode("utf-8")
            self._send(200, "application/json", payload)
        elif path == "/api/logs":
            qs = parse_qs(parsed.query)
            cat = qs.get("cat", ["ALL"])[0]
            limit = int(qs.get("limit", ["100"])[0])
            payload = json.dumps(query_logs(cat, limit), ensure_ascii=False).encode("utf-8")
            self._send(200, "application/json; charset=utf-8", payload)
        elif path == "/api/stats":
            payload = json.dumps(query_stats(), ensure_ascii=False).encode("utf-8")
            self._send(200, "application/json; charset=utf-8", payload)
        elif path == "/api/mes":
            st_summary = query_stats()
            runs = st_summary["total_arrivals"]
            errs = st_summary["total_errors"]
            denom = runs + errs
            mes_payload = {
                "equipment_id": "EV-6F-LINE01",
                "timestamp": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                "status": RUN_TEXT.get(int(state["D"].get(10, 0)), "UNKNOWN"),
                "current_floor": _current_floor_str(),
                "error_code": int(state["D"].get(12, 0)),
                "kpi": {
                    "total_trips": runs,
                    "ext_calls": st_summary["total_ext_calls"],
                    "int_calls": st_summary["total_int_calls"],
                    "door_cycles": st_summary["door_cycles"],
                    "error_count": errs,
                    "availability_pct": round((runs / denom * 100.0) if denom > 0 else 100.0, 1),
                },
            }
            self._send(200, "application/json; charset=utf-8", json.dumps(mes_payload, ensure_ascii=False).encode("utf-8"))
        elif path == "/api/logs/csv":
            csv_bytes = export_logs_csv()
            os.makedirs(DOCS_DIR, exist_ok=True)
            ts_name = f"scada_history_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
            save_path = os.path.join(DOCS_DIR, ts_name)
            with open(save_path, "wb") as f:
                f.write(csv_bytes)
            print(f"[CSV 저장] {save_path}")
            self._send(
                200,
                "text/csv; charset=utf-8",
                csv_bytes,
                {"Content-Disposition": f'attachment; filename="{ts_name}"'},
            )
        elif path == "/Elevator_ASM.glb":
            if os.path.exists(GLB_PATH):
                with open(GLB_PATH, "rb") as f:
                    self._send(200, "model/gltf-binary", f.read())
            else:
                self._send(404, "text/plain; charset=utf-8", b"Elevator_ASM.glb not found")
        else:
            self._send(404, "text/plain", b"Not Found")

    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0))
        body: dict[str, Any] = json.loads(self.rfile.read(length).decode("utf-8") or "{}")
        if self.path == "/api/config":
            with plc_lock:
                state["mode"] = str(body.get("mode", "plc"))
                state["ip"] = str(body.get("ip", state["ip"]))
                state["port"] = int(body.get("port", state["port"]))
                worker.close()
            add_log("시스템", f"모드 변경 → {state['mode'].upper()} ({state['ip']}:{state['port']})")
            self._send(200, "application/json", b'{"ok":true}')
        elif self.path == "/api/pulse":
            bit = int(body.get("bit", -1))
            ok = worker.write_bit(bit, 1)
            if ok:
                if not (17 <= bit <= 22):
                    add_log("제어", f"{BIT_LABELS.get(bit, f'비트 {bit}')} 입력")
                if state["mode"] == "plc":
                    threading.Timer(0.18, worker.write_bit, args=(bit, 0)).start()
            self._send(200, "application/json", json.dumps({"ok": ok}).encode())
        elif self.path == "/api/toggle":
            bit = int(body.get("bit", -1))
            bits_list: list[int] = state["bits"]
            cur = 1 if (0 <= bit < len(bits_list) and bits_list[bit]) else 0
            new_val = 0 if cur else 1
            ok = worker.write_bit(bit, new_val)
            if ok:
                add_log("제어", f"{BIT_LABELS.get(bit, f'비트 {bit}')} {'ON' if new_val else 'OFF'}")
            self._send(200, "application/json", json.dumps({"ok": ok, "val": new_val}).encode())
        elif self.path == "/api/hold":
            bit = int(body.get("bit", -1))
            val = int(body.get("val", 0))
            first_press = val == 1 and bit not in hold_bits
            if val:
                hold_bits[bit] = time.time() + 0.6
            else:
                hold_bits.pop(bit, None)
            ok = worker.write_bit(bit, val)
            if ok and first_press:
                add_log("제어", f"{BIT_LABELS.get(bit, f'비트 {bit}')} 누름 시작")
            self._send(200, "application/json", json.dumps({"ok": ok}).encode())
        elif self.path == "/api/pm/reset":
            fl_key = normalize_floor_key(body.get("floor"))
            if not fl_key:
                self._send(400, "application/json; charset=utf-8", b'{"ok":false,"error":"invalid floor"}')
                return
            reset_ts = reset_floor_pm(fl_key)
            payload = json.dumps({"ok": True, "floor": fl_key, "reset_ts": reset_ts}, ensure_ascii=False).encode("utf-8")
            self._send(200, "application/json; charset=utf-8", payload)
        elif self.path == "/api/logs/csv":
            csv_bytes = export_logs_csv()
            os.makedirs(DOCS_DIR, exist_ok=True)
            ts_name = f"scada_history_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
            save_path = os.path.join(DOCS_DIR, ts_name)
            with open(save_path, "wb") as f:
                f.write(csv_bytes)
            print(f"[CSV 저장] {save_path}")
            payload = json.dumps({"ok": True, "filename": ts_name, "path": save_path}, ensure_ascii=False).encode("utf-8")
            self._send(200, "application/json; charset=utf-8", payload)
        elif self.path == "/api/logs/clear":
            since_id = clear_log_view()
            payload = json.dumps({"ok": True, "since_id": since_id}).encode("utf-8")
            self._send(200, "application/json", payload)
        elif self.path == "/api/logs/restore":
            restore_log_view()
            self._send(200, "application/json", b'{"ok":true}')
        else:
            self._send(404, "application/json", b'{"ok":false}')


if __name__ == "__main__":
    os.makedirs(DOCS_DIR, exist_ok=True)
    init_db()
    add_log("시스템", "SCADA 서버 시작")
    threading.Thread(target=bg_loop, daemon=True).start()
    threading.Thread(target=auto_report_loop, args=(300,), daemon=True).start()
    print(f"[SCADA 시작] http://localhost:{PORT}  (GLB: {GLB_PATH}, DB: {DB_PATH}, DOCS: {DOCS_DIR})")
    ThreadingHTTPServer(("0.0.0.0", PORT), Handler).serve_forever()
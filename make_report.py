# -*- coding: utf-8 -*-
"""
make_report.py
scada_history.db를 분석해 엑셀에서 바로 열리는 일일/누적 가동 보고서(CSV)를 docs 폴더에 생성합니다.
- 총 도착 운행 횟수, 외부 물리 호출(P40~P49), 내부 호출(M11~M16), 에러 횟수, 정상 가동률(%), 에러율(%)
- 평균 주행 사이클 타임(출발 -> 도착 소요 시간)
- 1F~6F 층별 도착 · 외부 물리 호출 · 내부 호출 빈도
"""
import csv
import os
import sqlite3
from datetime import datetime

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
DB_PATH = os.path.join(BASE_DIR, "scada_history.db")
DOCS_DIR = os.path.join(BASE_DIR, "docs")


def generate_report(target_date: str | None = None):
    if not os.path.exists(DB_PATH):
        print(f"[오류] DB 파일이 없습니다: {DB_PATH}")
        return

    # 날짜 미지정 시 오늘 날짜 기준 (전체 기간을 보려면 target_date="")
    if target_date is None:
        target_date = datetime.now().strftime("%Y-%m-%d")

    conn = sqlite3.connect(DB_PATH)
    if target_date:
        rows = conn.execute(
            "SELECT id, ts, category, floor, message, freq FROM event_logs WHERE ts LIKE ? ORDER BY id ASC",
            (f"{target_date}%",),
        ).fetchall()
        label = target_date
    else:
        rows = conn.execute(
            "SELECT id, ts, category, floor, message, freq FROM event_logs ORDER BY id ASC"
        ).fetchall()
        label = "ALL"
    conn.close()

    if not rows:
        print(f"[안내] '{label}' 조건에 해당하는 DB 기록이 없습니다.")
        return

    arrivals = {f"{f}F": 0 for f in range(1, 7)}
    ext_calls = {f"{f}F": 0 for f in range(1, 7)}
    int_calls = {f"{f}F": 0 for f in range(1, 7)}
    door_opens = 0
    error_cnt = 0
    cycle_times: list[float] = []
    start_ts: datetime | None = None

    for _, ts_str, cat, fl, msg, _ in rows:
        dt = datetime.strptime(ts_str, "%Y-%m-%d %H:%M:%S")

        if cat == "운행":
            if "상승 운행" in msg or "하강 운행" in msg:
                start_ts = dt
            elif "도착 (정위치 완료)" in msg:
                if fl in arrivals:
                    arrivals[fl] += 1
                if start_ts is not None:
                    sec = (dt - start_ts).total_seconds()
                    if 0 < sec <= 120:
                        cycle_times.append(sec)
                    start_ts = None
        elif cat == "제어":
            for f in range(1, 7):
                if msg.startswith(f"{f}층 호출"):
                    if "[외부" in msg:
                        ext_calls[f"{f}F"] += 1
                    else:
                        int_calls[f"{f}F"] += 1
        elif cat == "도어" and "열림" in msg:
            door_opens += 1
        elif cat == "에러":
            error_cnt += 1

    total_runs = sum(arrivals.values())
    total_ext = sum(ext_calls.values())
    total_int = sum(int_calls.values())
    denom = total_runs + error_cnt
    uptime_pct = (total_runs / denom * 100.0) if denom > 0 else 100.0
    error_pct = (error_cnt / denom * 100.0) if denom > 0 else 0.0
    avg_cycle = (sum(cycle_times) / len(cycle_times)) if cycle_times else 0.0

    os.makedirs(DOCS_DIR, exist_ok=True)
    out_name = f"daily_report_{label.replace('-', '')}.csv"
    out_path = os.path.join(DOCS_DIR, out_name)

    # 엑셀 한글 깨짐 방지를 위해 UTF-8 BOM(\ufeff) 포함 저장
    with open(out_path, "w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["[6층 승강기 SCADA 일일 가동 보고서]"])
        w.writerow(["보고서 기준일", label])
        w.writerow(["생성 시각", datetime.now().strftime("%Y-%m-%d %H:%M:%S")])
        w.writerow([])

        w.writerow(["1. 핵심 설비 지표 (KPI)", "수치", "비고"])
        w.writerow(["총 도착 운행 횟수", f"{total_runs} 회", "정상 정위치 완료 기준"])
        w.writerow(["외부 물리 호출 횟수", f"{total_ext} 회", "승강장 버튼(P40~P49) 접점 노후화 지표"])
        w.writerow(["내부 호출 횟수", f"{total_int} 회", "HMI·웹 SCADA(M11~M16) 목적지 호출"])
        w.writerow(["도어 누적 개폐 횟수", f"{door_opens} 회", "공압 실린더/솔밸브 예방보전 지표"])
        w.writerow(["에러 / 비상정지 건수", f"{error_cnt} 건", "비상정지(P4F), 문열림(D12=2) 등"])
        w.writerow(["정상 가동률", f"{uptime_pct:.1f} %", "정상운행 / (정상운행 + 에러)"])
        w.writerow(["에러율", f"{error_pct:.1f} %", "에러 / (정상운행 + 에러)"])
        w.writerow(["평균 주행 사이클 타임", f"{avg_cycle:.2f} 초", f"유효 측정 {len(cycle_times)}건 평균"])
        w.writerow([])

        w.writerow(["2. 층별 가동 통계", "도착 횟수", "외부 물리 호출(P40~49)", "내부 호출(M11~16)", "총 호출 횟수"])
        for fl_key in [f"{f}F" for f in range(1, 7)]:
            e_cnt = ext_calls[fl_key]
            i_cnt = int_calls[fl_key]
            w.writerow([fl_key, arrivals[fl_key], e_cnt, i_cnt, e_cnt + i_cnt])
        w.writerow([])

        w.writerow(["3. 상세 동작 로그 (원본)"])
        w.writerow(["ID", "동작 시각", "구분", "층", "동작 내용", "주파수"])
        w.writerows(rows)

    print(f"[완료] 가동 보고서 생성됨: {out_path}")
    print(
        f"  - 운행: {total_runs}회 | 외부호출: {total_ext}회 | 내부호출: {total_int}회 "
        f"| 에러: {error_cnt}건 | 가동률: {uptime_pct:.1f}% | 평균 주행: {avg_cycle:.2f}초"
    )


if __name__ == "__main__":
    # 오늘 날짜 보고서 및 전체 누적 보고서를 docs 폴더에 생성
    generate_report()
    generate_report("")
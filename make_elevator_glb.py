# -*- coding: utf-8 -*-
"""
make_elevator_glb.py
6층 승강기 트레이닝 설비 CAD(.glb) 생성기 (Python 표준 라이브러리만 사용)
- 1~6층 균등 배치 (0.50 ~ 1.80): 1층이 하단 프레임 위로 깔끔하게 올라오도록 조정
- 6층 버튼 박스: 위쪽 비상정지(107_EMG_Button), 아래쪽 6층 하행 버튼
"""
import json
import math
import os
import struct
from typing import Any

OUT_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "Elevator_ASM.glb")


def make_box(w: float, h: float, d: float):
    hw, hh, hd = w / 2.0, h / 2.0, d / 2.0
    faces = [
        ((0, 0, 1),  [(-hw, -hh,  hd), ( hw, -hh,  hd), ( hw,  hh,  hd), (-hw,  hh,  hd)]),
        ((0, 0, -1), [( hw, -hh, -hd), (-hw, -hh, -hd), (-hw,  hh, -hd), ( hw,  hh, -hd)]),
        ((1, 0, 0),  [( hw, -hh,  hd), ( hw, -hh, -hd), ( hw,  hh, -hd), ( hw,  hh,  hd)]),
        ((-1, 0, 0), [(-hw, -hh, -hd), (-hw, -hh,  hd), (-hw,  hh,  hd), (-hw,  hh, -hd)]),
        ((0, 1, 0),  [(-hw,  hh,  hd), ( hw,  hh,  hd), ( hw,  hh, -hd), (-hw,  hh, -hd)]),
        ((0, -1, 0), [(-hw, -hh, -hd), ( hw, -hh, -hd), ( hw, -hh,  hd), (-hw, -hh,  hd)]),
    ]
    pos: list[float] = []
    nrm: list[float] = []
    idx: list[int] = []
    for n, verts in faces:
        base = len(pos) // 3
        for v in verts:
            pos.extend(v)
            nrm.extend(n)
        idx.extend([base, base + 1, base + 2, base, base + 2, base + 3])
    return pos, nrm, idx


def make_cyl(r: float, h: float, seg: int = 18, axis: str = "y"):
    pos: list[float] = []
    nrm: list[float] = []
    idx: list[int] = []
    hh = h / 2.0

    def to_axis(x: float, y: float, z: float):
        if axis == "y":
            return (x, y, z)
        if axis == "x":
            return (y, x, z)
        return (x, z, y)

    for i in range(seg):
        a0 = 2.0 * math.pi * i / seg
        a1 = 2.0 * math.pi * (i + 1) / seg
        c0, s0 = math.cos(a0), math.sin(a0)
        c1, s1 = math.cos(a1), math.sin(a1)
        base = len(pos) // 3
        for (x, y, z), (nx, ny, nz) in [
            ((r * c0, -hh, r * s0), (c0, 0.0, s0)),
            ((r * c1, -hh, r * s1), (c1, 0.0, s1)),
            ((r * c1,  hh, r * s1), (c1, 0.0, s1)),
            ((r * c0,  hh, r * s0), (c0, 0.0, s0)),
        ]:
            pos.extend(to_axis(x, y, z))
            nrm.extend(to_axis(nx, ny, nz))
        idx.extend([base, base + 1, base + 2, base, base + 2, base + 3])

    for sign in (1.0, -1.0):
        y = hh * sign
        center_i = len(pos) // 3
        pos.extend(to_axis(0.0, y, 0.0))
        nrm.extend(to_axis(0.0, sign, 0.0))
        ring_start = len(pos) // 3
        for i in range(seg):
            a = 2.0 * math.pi * i / seg
            pos.extend(to_axis(r * math.cos(a), y, r * math.sin(a)))
            nrm.extend(to_axis(0.0, sign, 0.0))
        for i in range(seg):
            ni = (i + 1) % seg
            if sign > 0:
                idx.extend([center_i, ring_start + ni, ring_start + i])
            else:
                idx.extend([center_i, ring_start + i, ring_start + ni])
    return pos, nrm, idx


class GlbBuilder:
    def __init__(self):
        self.bin = bytearray()
        self.buffer_views: list[dict[str, Any]] = []
        self.accessors: list[dict[str, Any]] = []
        self.materials: list[dict[str, Any]] = []
        self.mat_map: dict[str, int] = {}
        self.meshes: list[dict[str, Any]] = []
        self.nodes: list[dict[str, Any]] = []
        self.root_children: list[int] = []

    def _pad4(self):
        while len(self.bin) % 4 != 0:
            self.bin.append(0)

    def mat(self, name: str, rgba: tuple[float, float, float, float], metal: float = 0.25, rough: float = 0.55) -> int:
        if name in self.mat_map:
            return self.mat_map[name]
        idx = len(self.materials)
        self.materials.append({
            "name": name,
            "pbrMetallicRoughness": {
                "baseColorFactor": list(rgba),
                "metallicFactor": metal,
                "roughnessFactor": rough,
            },
            "doubleSided": True,
        })
        self.mat_map[name] = idx
        return idx

    def _add_accessor(self, data_bytes: bytes, comp_type: int, acc_type: str, count: int, target: int,
                      mn: list[float] | None = None, mx: list[float] | None = None) -> int:
        self._pad4()
        offset = len(self.bin)
        self.bin.extend(data_bytes)
        bv_idx = len(self.buffer_views)
        self.buffer_views.append({
            "buffer": 0, "byteOffset": offset, "byteLength": len(data_bytes), "target": target
        })
        acc: dict[str, Any] = {
            "bufferView": bv_idx, "componentType": comp_type, "count": count, "type": acc_type
        }
        if mn is not None and mx is not None:
            acc["min"] = mn
            acc["max"] = mx
        acc_idx = len(self.accessors)
        self.accessors.append(acc)
        return acc_idx

    def add_mesh_node(self, name: str, geom: tuple[list[float], list[float], list[int]],
                      mat_idx: int, pos: tuple[float, float, float] = (0.0, 0.0, 0.0),
                      parent: int | None = None) -> int:
        verts, norms, indices = geom
        v_bytes = struct.pack(f"<{len(verts)}f", *verts)
        n_bytes = struct.pack(f"<{len(norms)}f", *norms)
        i_bytes = struct.pack(f"<{len(indices)}H", *indices)
        xs, ys, zs = verts[0::3], verts[1::3], verts[2::3]
        p_acc = self._add_accessor(
            v_bytes, 5126, "VEC3", len(verts) // 3, 34962,
            [min(xs), min(ys), min(zs)], [max(xs), max(ys), max(zs)]
        )
        n_acc = self._add_accessor(n_bytes, 5126, "VEC3", len(norms) // 3, 34962)
        i_acc = self._add_accessor(i_bytes, 5123, "SCALAR", len(indices), 34963)
        mesh_idx = len(self.meshes)
        self.meshes.append({
            "name": name,
            "primitives": [{"attributes": {"POSITION": p_acc, "NORMAL": n_acc}, "indices": i_acc, "material": mat_idx}]
        })
        node_idx = len(self.nodes)
        node: dict[str, Any] = {"name": name, "mesh": mesh_idx}
        if pos != (0.0, 0.0, 0.0):
            node["translation"] = [float(pos[0]), float(pos[1]), float(pos[2])]
        self.nodes.append(node)
        if parent is None:
            self.root_children.append(node_idx)
        else:
            children = self.nodes[parent].setdefault("children", [])
            children.append(node_idx)
        return node_idx

    def add_group(self, name: str, pos: tuple[float, float, float] = (0.0, 0.0, 0.0),
                  parent: int | None = None) -> int:
        node_idx = len(self.nodes)
        node: dict[str, Any] = {"name": name, "children": []}
        if pos != (0.0, 0.0, 0.0):
            node["translation"] = [float(pos[0]), float(pos[1]), float(pos[2])]
        self.nodes.append(node)
        if parent is None:
            self.root_children.append(node_idx)
        else:
            children = self.nodes[parent].setdefault("children", [])
            children.append(node_idx)
        return node_idx

    def save(self, filepath: str):
        self._pad4()
        gltf: dict[str, Any] = {
            "asset": {"version": "2.0", "generator": "Gemini Elevator CAD Builder"},
            "scene": 0,
            "scenes": [{"name": "Elevator_ASM", "nodes": self.root_children}],
            "nodes": self.nodes,
            "meshes": self.meshes,
            "materials": self.materials,
            "accessors": self.accessors,
            "bufferViews": self.buffer_views,
            "buffers": [{"byteLength": len(self.bin)}],
        }
        j_bytes = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
        while len(j_bytes) % 4 != 0:
            j_bytes += b" "
        total_len = 12 + 8 + len(j_bytes) + 8 + len(self.bin)
        with open(filepath, "wb") as f:
            f.write(struct.pack("<III", 0x46546C67, 2, total_len))
            f.write(struct.pack("<II", len(j_bytes), 0x4E4F534A))
            f.write(j_bytes)
            f.write(struct.pack("<II", len(self.bin), 0x004E4942))
            f.write(self.bin)


def build_elevator_glb(filepath: str = OUT_FILE):
    g = GlbBuilder()

    m_frame   = g.mat("Black_Profile",  (0.14, 0.16, 0.19, 1.0), 0.35, 0.45)
    m_yellow  = g.mat("Yellow_Shaft",   (0.84, 0.78, 0.16, 1.0), 0.40, 0.35)
    m_belt    = g.mat("Timing_Belt",    (0.09, 0.10, 0.12, 1.0), 0.10, 0.80)
    m_green   = g.mat("Green_Plate",    (0.11, 0.72, 0.39, 1.0), 0.20, 0.45)
    m_hmi     = g.mat("HMI_Screen",     (0.08, 0.62, 0.34, 1.0), 0.15, 0.25)
    m_motor   = g.mat("Motor_Gold",     (0.68, 0.64, 0.26, 1.0), 0.45, 0.40)
    m_gear    = g.mat("Gearbox_Olive",  (0.32, 0.34, 0.15, 1.0), 0.40, 0.50)
    m_panel   = g.mat("Slate_Panel",    (0.32, 0.35, 0.47, 1.0), 0.25, 0.50)
    m_purple  = g.mat("Purple_Bracket", (0.45, 0.14, 0.42, 1.0), 0.20, 0.50)
    m_duct    = g.mat("Pink_Duct",      (0.88, 0.72, 0.70, 1.0), 0.05, 0.65)
    m_car     = g.mat("Car_Body",       (0.33, 0.35, 0.38, 1.0), 0.35, 0.45)
    m_door    = g.mat("Car_Door",       (0.55, 0.58, 0.62, 1.0), 0.45, 0.35)
    m_silver  = g.mat("Metal_Silver",   (0.76, 0.79, 0.83, 1.0), 0.65, 0.30)
    m_emg_y   = g.mat("EMG_Collar",     (0.95, 0.82, 0.10, 1.0), 0.10, 0.45)
    m_emg_r   = g.mat("EMG_Red",        (0.85, 0.14, 0.14, 1.0), 0.10, 0.40)
    m_dark    = g.mat("PLC_Dark",       (0.16, 0.18, 0.22, 1.0), 0.20, 0.55)

    # 1. 메인 알루미늄 프로파일 프레임 + 하단 T자 캐스터 베이스
    frame_grp = g.add_group("Frame_Assembly")
    p = 0.042
    W, D, H = 0.62, 0.42, 2.24
    base_y = 0.09

    for sx in (-1, 1):
        for sz in (-1, 1):
            g.add_mesh_node(
                f"Profile_V_{sx}_{sz}", make_box(p, H, p), m_frame,
                (sx * W / 2, base_y + H / 2, sz * D / 2), frame_grp
            )

    for idx, y in enumerate([base_y + p / 2, base_y + 0.22, base_y + H - 0.34, base_y + H - p / 2]):
        for sz in (-1, 1):
            g.add_mesh_node(f"Profile_HX_{idx}_{sz}", make_box(W, p, p), m_frame, (0.0, y, sz * D / 2), frame_grp)
        for sx in (-1, 1):
            g.add_mesh_node(f"Profile_HZ_{idx}_{sx}", make_box(p, p, D), m_frame, (sx * W / 2, y, 0.0), frame_grp)

    wing_w = 0.26
    for sx in (-1, 1):
        wx = sx * (W / 2 + wing_w / 2)
        for y in (base_y + p / 2, base_y + 0.22):
            for sz in (-1, 1):
                g.add_mesh_node(f"Base_Wing_H_{sx}_{y:.2f}_{sz}", make_box(wing_w, p, p), m_frame, (wx, y, sz * D / 2), frame_grp)
        for sz in (-1, 1):
            g.add_mesh_node(f"Base_Wing_V_{sx}_{sz}", make_box(p, 0.22, p), m_frame, (sx * (W / 2 + wing_w - p / 2), base_y + 0.11, sz * D / 2), frame_grp)
        g.add_mesh_node(f"Base_Wing_Z_{sx}", make_box(p, p, D), m_frame, (sx * (W / 2 + wing_w - p / 2), base_y + p / 2, 0.0), frame_grp)

    caster_coords = [
        (-(W / 2 + wing_w - 0.08), -D / 2 + 0.04),
        ( (W / 2 + wing_w - 0.08), -D / 2 + 0.04),
        (-(W / 2 + wing_w - 0.08),  D / 2 - 0.04),
        ( (W / 2 + wing_w - 0.08),  D / 2 - 0.04),
    ]
    for i, (cx, cz) in enumerate(caster_coords, 1):
        c_grp = g.add_group(f"C-CJWS75-P_{i}", (cx, 0.045, cz), frame_grp)
        g.add_mesh_node(f"Caster_Bracket_{i}", make_box(0.06, 0.045, 0.05), m_silver, (0.0, 0.02, 0.0), c_grp)
        g.add_mesh_node(f"Caster_Wheel_{i}", make_cyl(0.036, 0.026, 16, "z"), m_frame, (0.0, -0.008, 0.0), c_grp)

    # 2. 노란 가이드 샤프트 2개 + 초록 플레이트 + 타이밍 벨트
    shaft_grp = g.add_group("Shaft_Drive_Assembly")
    shaft_y0, shaft_y1 = base_y + 0.16, base_y + H - 0.34
    shaft_len = shaft_y1 - shaft_y0
    shaft_yc = (shaft_y0 + shaft_y1) / 2.0
    for i, sx in enumerate((-0.18, 0.18), 1):
        g.add_mesh_node(f"샤프트_2000_{i}", make_cyl(0.012, shaft_len, 16, "y"), m_yellow, (sx, shaft_yc, 0.06), shaft_grp)

    g.add_mesh_node("Bottom_Green_Plate", make_box(0.46, 0.035, 0.10), m_green, (0.0, shaft_y0 - 0.02, 0.06), shaft_grp)
    g.add_mesh_node("Top_Green_Plate",    make_box(0.46, 0.035, 0.10), m_green, (0.0, shaft_y1 + 0.02, 0.06), shaft_grp)
    g.add_mesh_node("Timing_Belt", make_box(0.026, shaft_len + 0.22, 0.016), m_belt, (0.0, shaft_yc + 0.09, 0.055), shaft_grp)
    g.add_mesh_node("Pulley_Top",  make_cyl(0.036, 0.032, 16, "z"), m_silver, (0.0, shaft_y1 + 0.18, 0.055), shaft_grp)
    g.add_mesh_node("Pulley_Bot",  make_cyl(0.030, 0.032, 16, "z"), m_silver, (0.0, shaft_y0 + 0.02, 0.055), shaft_grp)

    # 3. 상부 AC 기어드 모터 + 감속기 + 초록 브라켓
    motor_grp = g.add_group("S9I90G-T1", (-0.08, base_y + H - 0.17, 0.06), frame_grp)
    g.add_mesh_node("Motor_Mount_Plate", make_box(0.24, 0.12, 0.02), m_green, (0.04, 0.0, -0.05), motor_grp)
    g.add_mesh_node("Motor_Gearbox",     make_box(0.11, 0.11, 0.10), m_gear,  (0.02, 0.0, 0.01), motor_grp)
    g.add_mesh_node("Motor_Body",        make_cyl(0.052, 0.15, 20, "x"), m_motor, (-0.10, 0.0, 0.01), motor_grp)

    # 4. 우측 컬럼: 1~6층 균등 배치 (1층이 하단 프레임 위로 깔끔하게 올라옴)
    floor_ys = [0.50, 0.76, 1.02, 1.28, 1.54, 1.80]
    io_grp = g.add_group("Floor_IO_Assembly")

    for idx, fy in enumerate(floor_ys):
        fl = idx + 1
        btn_mat = g.mat(f"Mat_Btn_{fl}F", (0.32, 0.35, 0.47, 1.0), 0.25, 0.50)
        # 우측 기둥 바깥 옆면으로 배치해 가려짐 방지
        b_box = g.add_mesh_node(
            f"106_Button_{fl}F", make_box(0.075, 0.135, 0.065), btn_mat,
            (W / 2 + 0.058, fy, D / 2), io_grp
        )

        # 6층: 아래쪽(-0.032)에 하행 버튼, 위쪽(+0.030)에 비상정지 버튼
        btn_offsets = [0.0] if fl == 1 else ([-0.032] if fl == 6 else [-0.030, 0.030])
        for bi, by in enumerate(btn_offsets):
            g.add_mesh_node(f"Btn_Ring_{fl}F_{bi}", make_cyl(0.017, 0.012, 14, "z"), m_silver, (0.0, by, 0.034), b_box)
            g.add_mesh_node(f"Btn_Cap_{fl}F_{bi}",  make_cyl(0.012, 0.016, 14, "z"), m_dark,   (0.0, by, 0.038), b_box)

        if fl == 6:
            g.add_mesh_node("107_EMG_Collar", make_cyl(0.024, 0.010, 16, "z"), m_emg_y, (0.0, 0.030, 0.034), b_box)
            g.add_mesh_node("107_EMG_Button", make_cyl(0.018, 0.024, 16, "z"), m_emg_r, (0.0, 0.030, 0.044), b_box)

        for tag, dy in (("Lo", -0.042), ("Hi", 0.042)):
            s_mat = g.mat(f"Mat_Sensor_{fl}F_{tag}", (0.12, 0.70, 0.38, 1.0), 0.20, 0.40)
            g.add_mesh_node(f"Bracket_{fl}F_{tag}", make_box(0.055, 0.024, 0.040), m_purple, (W / 2 - 0.07, fy + dy, 0.095), io_grp)
            g.add_mesh_node(f"BUP-30_Sensor_{fl}F_{tag}", make_box(0.028, 0.020, 0.026), s_mat, (W / 2 - 0.105, fy + dy, 0.085), io_grp)

    # 5. 이동식 엘리베이터 카 (1층 0.50 위치 시작)
    car_grp = g.add_group("Car_Body_Assembly", (0.0, floor_ys[0], 0.06))
    g.add_mesh_node("Car_Housing", make_box(0.42, 0.22, 0.15), m_car, (0.0, 0.0, -0.01), car_grp)
    for sx in (-0.18, 0.18):
        g.add_mesh_node(f"LMHM16_{sx:+.2f}", make_cyl(0.022, 0.09, 14, "y"), m_silver, (sx, 0.0, 0.0), car_grp)
    g.add_mesh_node("Car_Door_L", make_box(0.11, 0.16, 0.014), m_door, (-0.058, 0.0, 0.072), car_grp)
    g.add_mesh_node("Car_Door_R", make_box(0.11, 0.16, 0.014), m_door, ( 0.058, 0.0, 0.072), car_grp)
    g.add_mesh_node("HMI_Bezel",      make_box(0.20, 0.13, 0.018), m_frame, (0.0, 0.0, 0.084), car_grp)
    g.add_mesh_node("3D-TOPRW0700WD", make_box(0.175, 0.105, 0.012), m_hmi, (0.0, 0.0, 0.092), car_grp)

    # 6. 후면 제어반 3종 + 핑크 배선덕트 + PLC/공압 부품
    rear_grp = g.add_group("Rear_Control_Panels", (0.0, 0.0, -D / 2 - 0.01))
    g.add_mesh_node("211_Sub_Panel", make_box(0.56, 0.34, 0.015), m_panel, (0.0, 1.84, 0.0), rear_grp)
    for dy in (-0.11, 0.11):
        g.add_mesh_node(f"300_Duct_Sub_{dy:+.2f}", make_box(0.50, 0.045, 0.036), m_duct, (0.0, 1.84 + dy, -0.025), rear_grp)
    g.add_mesh_node("DIN_Rail_Sub", make_box(0.46, 0.032, 0.025), m_silver, (0.0, 1.84, -0.02), rear_grp)

    g.add_mesh_node("211_Main_Panel", make_box(0.56, 0.56, 0.015), m_panel, (0.0, 1.36, 0.0), rear_grp)
    for dy in (-0.22, 0.22):
        g.add_mesh_node(f"301_Duct_H_{dy:+.2f}", make_box(0.50, 0.042, 0.038), m_duct, (0.0, 1.36 + dy, -0.026), rear_grp)
    for sx in (-0.23, 0.23):
        g.add_mesh_node(f"301_Duct_V_{sx:+.2f}", make_box(0.042, 0.40, 0.038), m_duct, (sx, 1.36, -0.026), rear_grp)
    g.add_mesh_node("250_XBC-DR32H",  make_box(0.22, 0.11, 0.075), m_dark,   (0.04, 1.41, -0.045), rear_grp)
    g.add_mesh_node("251_MCCB_SMPS",  make_box(0.11, 0.10, 0.065), m_motor,  (-0.13, 1.42, -0.04), rear_grp)
    g.add_mesh_node("Terminal_Block", make_box(0.36, 0.045, 0.040), m_silver, (0.0, 1.24, -0.028), rear_grp)

    g.add_mesh_node("212_Air_Panel", make_box(0.36, 0.34, 0.015), m_panel, (0.06, 0.88, 0.0), rear_grp)
    g.add_mesh_node("302_Duct_Air",  make_box(0.26, 0.038, 0.032), m_duct, (0.06, 0.81, -0.024), rear_grp)
    g.add_mesh_node("252_Regulator", make_cyl(0.030, 0.11, 14, "y"), m_dark, (-0.02, 0.96, -0.045), rear_grp)
    g.add_mesh_node("254_Sol_Valve", make_box(0.12, 0.055, 0.050), m_gear, (0.11, 0.90, -0.035), rear_grp)

    g.save(filepath)
    print(f"[완료] {filepath} 생성됨 ({os.path.getsize(filepath):,} bytes, 노드 {len(g.nodes)}개)")


if __name__ == "__main__":
    build_elevator_glb()
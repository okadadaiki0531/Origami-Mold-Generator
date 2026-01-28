import math
import ezdxf
import numpy as np
import os
from collections import defaultdict
from dataclasses import dataclass
from typing import List, Tuple, Dict, Optional
from shapely.geometry import LineString, Point, Polygon
from shapely.strtree import STRtree

# =================================================================
# プログラム名: 04_optimizer.py
# 概要: 交点付近でオフセット線同士が干渉する箇所を検出し、反復計算によって端点を後退させる。
# =================================================================

# ========= 設定 (パスとパラメータ) =========
INPUT_DXF  = "data/processed/03_offset.dxf"     # 入力：平行オフセット線追加済みDXF
OUTPUT_DXF = "data/processed/04_optimized.dxf"  # 出力：交差処理済みDXF

OFFSET_LAYER_KEY = "OFFSET_PARALLEL"

# 交差処理パラメータ（ベース）
TRIM_BACK       = 0.03     # 基準後退距離 [mm]
TRIM_BACK_MIN   = 0.01     # 最小後退距離 [mm] (矩形縮小判定/安全マージンに使用)
TRIM_BACK_MAX   = 0.10     # 最大後退距離 [mm] 
MIN_LEN         = 0.50     # 過短線の消失防止 最低長
MAX_ITERS       = 15       # 反復上限
CHANGE_THR      = 1e-5     # 総移動量の収束判定 [mm]

# 片側トリムの最大割合（過剰短縮を抑制）
MAX_TRIM_RATIO  = 0.40     # 各端の短縮は元長Lの33%を上限にする (必要に応じて調整してください)

# ペアリング（同一元線の左右2本）判定パラメータ
ANGLE_TOL_DEG   = 1.5      # 平行角度許容
ANGLE_TOL       = math.radians(ANGLE_TOL_DEG)
PAIR_DIST       = 1.00     # 左右線の理論距離 2*OFFSET(=0.5) ≈ 1.0mm
PAIR_DIST_TOL   = 0.30     # ペア距離の許容幅
MIN_OVERLAP     = 0.50     # 投影重なり最小長 [mm]

# === 優先ルール設定（長い方を短くする） ===
PRIORITY_POLICY = "longer"     # 固定: 交点では "長い方" を短縮
LENGTH_TIE_EPS  = 1e-6         # 長さ同値の判定閾値
TIE_BREAKER     = "id_desc"    # 同長タイ: ID大きい方
# =====================================

def seg_vec(p, q): return (q[0]-p[0], q[1]-p[1])
def vlen(v): return math.hypot(v[0], v[1])
def unit(v):
    L = vlen(v)
    return (0.0, 0.0) if L < 1e-12 else (v[0]/L, v[1]/L)
def dot(a, b): return a[0]*b[0] + a[1]*b[1]
def angle_between(u, v):
    u = unit(u); v = unit(v)
    c = max(-1.0, min(1.0, dot(u, v)))
    return math.acos(c)

def line_to_ls(e) -> LineString:
    return LineString([(e.dxf.start.x, e.dxf.start.y), (e.dxf.end.x, e.dxf.end.y)])

def project_param_on_line(Ls: LineString, P: Tuple[float,float]) -> float:
    """0..length の距離パラメータ"""
    return Ls.project(Point(P))

def point_at_s(Ls: LineString, s: float) -> Tuple[float,float]:
    pt = Ls.interpolate(s)
    return (pt.x, pt.y)

def overlap_on_base(base: LineString, other: LineString) -> float:
    L = base.length
    s0 = base.project(Point(other.coords[0]))
    s1 = base.project(Point(other.coords[-1]))
    a, b = sorted((max(0.0, min(L, s0)), max(0.0, min(L, s1))))
    return max(0.0, min(b, L) - max(a, 0.0))

def normal_distance(a: LineString, b: LineString) -> float:
    mid = a.interpolate(0.5, normalized=True)
    return mid.distance(b)

def clamp(x, lo, hi): return max(lo, min(hi, x))

@dataclass
class TrimReq:
    start: float = 0.0  # 始端からの必要後退長
    end:   float = 0.0  # 終端からの必要後退長

@dataclass
class LineRec:
    id: int
    geom: LineString
    layer: str
    color: int
    original_len: float = 0.0  # 元の長さ
    pair_id: Optional[int] = None  # 同期対象ID

def create_rect_polygon(line_a: LineString, line_b: LineString) -> Polygon:
    s_a, t_a = line_a.coords[0], line_a.coords[-1]
    s_b, t_b = line_b.coords[0], line_b.coords[-1]
    
    coords = [s_a, s_b, t_b, t_a]
    return Polygon(coords)

# ========= DXF 読み込み =========
doc = ezdxf.readfile(INPUT_DXF)
msp = doc.modelspace()

yellow_ents = []
other_ents  = []
for e in msp.query("LINE"):
    if OFFSET_LAYER_KEY in e.dxf.layer.upper():
        yellow_ents.append(e)
    else:
        other_ents.append(e)

lines: Dict[int, LineRec] = {}
for i, e in enumerate(yellow_ents):
    Ls = line_to_ls(e)
    lines[i] = LineRec(
        id=i,
        geom=Ls,
        layer=e.dxf.layer,
        color=e.dxf.color,
        original_len=Ls.length,  # ★初期長を保存
        pair_id=None
    )

_ids   = list(lines.keys())
_geoms = [lines[i].geom for i in _ids]
_tree  = STRtree(_geoms)

# ========= ペアリング検出（左右2本 =========
idx_list = list(lines.keys())
for i in idx_list:
    if lines[i].pair_id is not None:
        continue
    Li = lines[i].geom
    vi = seg_vec(Li.coords[0], Li.coords[-1])
    best = None
    best_score = -1.0
    for j in idx_list:
        if j == i or lines[j].pair_id is not None:
            continue
        Lj = lines[j].geom
        vj = seg_vec(Lj.coords[0], Lj.coords[-1])
        if angle_between(vi, vj) > ANGLE_TOL:
            continue
        nd = normal_distance(Li, Lj)
        if abs(nd - PAIR_DIST) > PAIR_DIST_TOL:
            continue
        ov = max(overlap_on_base(Li, Lj), overlap_on_base(Lj, Li))
        if ov < MIN_OVERLAP:
            continue
        score = ov - abs(nd - PAIR_DIST) * 0.1
        if score > best_score:
            best_score = score
            best = j
    if best is not None:
        lines[i].pair_id = best
        lines[best].pair_id = i

# ========= 矩形重なり処理（敗者決定: 長い方を短縮）=========
def tie_breaker(A: LineRec, B: LineRec) -> LineRec:
    if TIE_BREAKER == "id_desc":
        return A if A.id > B.id else B
    return A if A.id > B.id else B

def gather_events(cur_lines: Dict[int, LineRec]) -> Dict[int, TrimReq]:
    req: Dict[int, TrimReq] = defaultdict(TrimReq)
    rects: Dict[int, Polygon] = {}
    pair_groups: Dict[int, List[int]] = defaultdict(list)
    
    # 矩形を縮小し、内部重なりを判定するための距離
    SHRINK_DIST = 0

    # 1. ペアグループ化 & 矩形生成 
    rect_ids_map: Dict[int, LineRec] = {}
    for i in _ids:
        rec = cur_lines[i]
        
        if rec.pair_id is None or i > rec.pair_id:
            continue
        
        j = rec.pair_id
        Lj = cur_lines[j]
        
        if rec.geom.length < MIN_LEN or Lj.geom.length < MIN_LEN: 
            continue 
        
        try:
            rect = create_rect_polygon(rec.geom, Lj.geom)
            rects[i] = rect
            pair_groups[i] = [i, j]
            rect_ids_map[i] = rec
        except Exception:
            continue

    rect_ids = list(rects.keys())
    
    # 2. 矩形重なり検出
    for idx_i in rect_ids:
        Ri = rects[idx_i]
        Li_rec = rect_ids_map[idx_i]
        
        Ri_check = Ri.buffer(-SHRINK_DIST)
        if Ri_check.is_empty: continue
        
        for idx_j in rect_ids:
            if idx_i >= idx_j:
                continue
            
            Rj = rects[idx_j]
            Lj_rec = rect_ids_map[idx_j]

            Rj_check = Rj.buffer(-SHRINK_DIST)
            if Rj_check.is_empty: continue

            # 縮小された領域が重なるか？（内部重なり判定）
            if Ri_check.intersects(Rj_check):
                
                # 3. 敗者の決定 (長い方を短くする)
                Li_len = Li_rec.geom.length
                Lj_len = Lj_rec.geom.length
                
                if abs(Li_len - Lj_len) <= LENGTH_TIE_EPS:
                    loser_id = max(idx_i, idx_j)
                else:
                    loser_id = idx_i if Li_len > Lj_len else idx_j
                    
                loser_lines = pair_groups[loser_id]
                loser_line_rec = rect_ids_map[loser_id]
                loser_line = loser_line_rec.geom

                # 4. 後退量の計算（重なり領域の端から安全マージン分後退）
                # 重なりは Ri と Rj (元のサイズ) の重なりを使用する
                intersection = Ri.intersection(Rj)
                if intersection.is_empty or intersection.geom_type not in ["Polygon", "MultiPolygon", "GeometryCollection"]: 
                    continue
                
                inter_boundary = intersection.boundary
                
                inter_points = []
                if inter_boundary.geom_type == "LineString":
                     inter_points.extend(list(inter_boundary.coords))
                elif inter_boundary.geom_type == "MultiLineString":
                     for g in inter_boundary.geoms:
                         if g.geom_type == "LineString":
                             inter_points.extend(list(g.coords))
                elif inter_boundary.geom_type == "Point":
                    inter_points.append(inter_boundary.coords[0])
                else:
                    continue
                    
                if not inter_points: continue
                
                s_vals = [project_param_on_line(loser_line, p) for p in inter_points]
                
                L = loser_line.length
                s_min = clamp(min(s_vals), 0.0, L) # 投影区間の始端（始点からの距離）
                s_max = clamp(max(s_vals), 0.0, L) # 投影区間の終端（始点からの距離）
                
                # 安全マージン（backoff）の適用
                backoff = TRIM_BACK_MIN 

                # --- 新しいシンプルな局所トリム要求の決定 ---
                
                req_s = 0.0
                # 重なりが始点側にあるか？ (重なりの終端s_maxが始点から離れている)
                # 投影区間の始点が線分に近接しているか？
                if s_min < L * MAX_TRIM_RATIO: 
                     req_s = max(0.0, s_max + backoff)
                
                req_e = 0.0
                # 重なりが終点側にあるか？ (重なりの始点s_minが終点から離れている)
                # 投影区間の終点が線分に近接しているか？
                if L - s_max < L * MAX_TRIM_RATIO:
                     req_e = max(0.0, L - s_min + backoff)

                # 敗者の両方のオフセット線に要求を適用
                for line_id in loser_lines:
                    # 既に設定されている最大値と比較して、より大きな短縮要求を採用
                    req[line_id].start = max(req[line_id].start, req_s)
                    req[line_id].end = max(req[line_id].end, req_e)

    return req

def apply_trim(cur_lines: Dict[int, LineRec], req: Dict[int, TrimReq]) -> float:
    """要求に従い端点を詰める。（ペア同期なし）"""
    total_move = 0.0
    new_geoms: Dict[int, LineString] = {}

    # --- 個別要求（片側上限付き）を反映 ---
    for i, rec in cur_lines.items():
        Ls = rec.geom
        L = Ls.length
        need = req.get(i, TrimReq())

        # 片側上限（割合）を厳守
        max_side = max(0.0, min(MAX_TRIM_RATIO * L, L - MIN_LEN))
        
        # 始点側の短縮量を決定 (絶対距離)
        s_trim = min(need.start, max_side)
        
        # 終点側の短縮量を決定 (絶対距離)
        e_max_side = max(0.0, min(MAX_TRIM_RATIO * L, L - MIN_LEN - s_trim))
        e_trim = min(need.end, e_max_side)

        s_new = s_trim
        t_new = L - e_trim

        if t_new - s_new < MIN_LEN:
            # 最低長を確保（中央寄せ）
            mid = L / 2.0
            s_new = max(0.0, mid - MIN_LEN/2)
            t_new = min(L,   mid + MIN_LEN/2)

        P0 = point_at_s(Ls, s_new)
        P1 = point_at_s(Ls, t_new)
        
        moved = abs(s_new - 0.0) + abs(L - t_new)
        total_move += moved
        new_geoms[i] = LineString([P0, P1])

    # --- 最終反映（ペア同期なし） ---
    for i in cur_lines.keys():
        # ペア同期を削除したため、ここで new_geoms を cur_lines に反映する
        cur_lines[i].geom = new_geoms[i]
        
    return total_move

# ========= 反復処理 =========
for it in range(1, MAX_ITERS + 1):
    req = gather_events(lines)
    moved = apply_trim(lines, req)
    print(f"[iter {it}] total_change={moved:.4f}")
    if moved < CHANGE_THR:
        break

# ★★★ トータルトリム量の計算と出力 ★★★
total_trim_length = 0.0
for i, rec in lines.items():
    if rec.original_len > MIN_LEN:
        trim_amount = rec.original_len - rec.geom.length
        # 実際にトリムされた量が負（つまり伸長）または非常に小さい場合は無視
        if trim_amount > 1e-6:
            total_trim_length += trim_amount

print(f"\n--- 結果サマリ ---")
print(f"✅ 最終的なトータルトリム量: {total_trim_length:.4f} [mm]")

# ========= DXF 出力 =========
new_doc = ezdxf.new()
nmsp = new_doc.modelspace()

for layer in doc.layers:
    nm = layer.dxf.name
    if nm not in new_doc.layers:
        new_doc.layers.add(
            nm, color=layer.dxf.color,
            linetype=layer.dxf.linetype,
            lineweight=layer.dxf.lineweight
        )

for e in other_ents:
    nmsp.add_line(
        (e.dxf.start.x, e.dxf.start.y),
        (e.dxf.end.x,   e.dxf.end.y),
        dxfattribs={"layer": e.dxf.layer, "color": e.dxf.color}
    )

for i, rec in lines.items():
    s = rec.geom.coords[0]; t = rec.geom.coords[-1]
    if rec.geom.length >= MIN_LEN:
        nmsp.add_line(s, t, dxfattribs={"layer": rec.layer, "color": rec.color})

new_doc.saveas(OUTPUT_DXF)
print(f"✅ 完了: {OUTPUT_DXF}")

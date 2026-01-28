import ezdxf
from shapely.geometry import LineString
from shapely.ops import unary_union
import math

# =================================================================
# プログラム名: 02_trim.py
# 概要: 折り筋の端点において、外枠との不要な重なりや干渉を微小量トリムする。
# =================================================================

# ========= 設定 (パラメータ) =========
INPUT_DXF = "data/processed/01_scaled.dxf"     # 入力：スケール済みDXF
OUTPUT_DXF = "data/processed/02_trimmed.dxf"   # 出力：端点トリム済みDXF

# 幾何学パラメータ
TRIM_RADIUS = 0.01                             # トリム半径 [mm]
# =====================================

doc = ezdxf.readfile(INPUT_DXF)
msp = doc.modelspace()
lines = [e for e in msp.query("LINE")]

if not lines:
    raise ValueError("❌ LINEエンティティが見つかりません")

# --- 外枠検出 ---
xs = [p for e in lines for p in (e.dxf.start.x, e.dxf.end.x)]
ys = [p for e in lines for p in (e.dxf.start.y, e.dxf.end.y)]
outer_bounds = (min(xs), max(xs), min(ys), max(ys))

def is_outer_line(e, bounds):
    minx, maxx, miny, maxy = bounds
    sx, sy = e.dxf.start.x, e.dxf.start.y
    ex, ey = e.dxf.end.x, e.dxf.end.y
    return ((sx in (minx, maxx) or sy in (miny, maxy)) and
            (ex in (minx, maxx) or ey in (miny, maxy)))

outer_lines = [e for e in lines if is_outer_line(e, outer_bounds)]
inner_lines = [e for e in lines if e not in outer_lines]

# --- 処理前合計長（外枠除外） ---
length_before = sum(
    math.hypot(
        e.dxf.end.x - e.dxf.start.x,
        e.dxf.end.y - e.dxf.start.y
    )
    for e in inner_lines
)

# --- shapely LineString 変換 ---
line_geoms = [
    LineString([(e.dxf.start.x, e.dxf.start.y),
                (e.dxf.end.x,   e.dxf.end.y)])
    for e in inner_lines
]

outer_geoms = [
    LineString([(e.dxf.start.x, e.dxf.start.y),
                (e.dxf.end.x,   e.dxf.end.y)])
    for e in outer_lines
]

# --- 交点計算 ---
intersection_points = []

for i in range(len(line_geoms)):
    for j in range(i + 1, len(line_geoms)):
        inter = line_geoms[i].intersection(line_geoms[j])
        if not inter.is_empty and inter.geom_type == "Point":
            intersection_points.append(inter)

for l in line_geoms:
    for outer in outer_geoms:
        inter = l.intersection(outer)
        if not inter.is_empty and inter.geom_type == "Point":
            intersection_points.append(inter)

# --- 交点バッファ ---
trim_zones = [pt.buffer(TRIM_RADIUS) for pt in intersection_points]
trim_union = unary_union(trim_zones) if trim_zones else None

# --- トリミング処理 ---
trimmed_lines = []

for e, geom in zip(inner_lines, line_geoms):
    if trim_union is None:
        trimmed_lines.append((
            (geom.coords[0][0], geom.coords[0][1]),
            (geom.coords[-1][0], geom.coords[-1][1]),
            e.dxf.layer,
            e.dxf.color
        ))
        continue

    diff = geom.difference(trim_union)
    if diff.is_empty:
        continue

    parts = []
    if diff.geom_type == "LineString":
        parts = [diff]
    elif diff.geom_type == "MultiLineString":
        parts = list(diff.geoms)
    elif diff.geom_type == "GeometryCollection":
        parts = [g for g in diff.geoms if g.geom_type == "LineString"]

    for part in parts:
        coords = list(part.coords)
        if len(coords) >= 2:
            trimmed_lines.append((
                (coords[0][0], coords[0][1]),
                (coords[-1][0], coords[-1][1]),
                e.dxf.layer,
                e.dxf.color
            ))

# --- 処理後合計長 ---
length_after = sum(
    math.hypot(t[0] - s[0], t[1] - s[1])
    for s, t, _, _ in trimmed_lines
)

# --- 新しいDXF ---
new_doc = ezdxf.new()
new_msp = new_doc.modelspace()

# 外枠
for e in outer_lines:
    new_msp.add_line(
        (e.dxf.start.x, e.dxf.start.y),
        (e.dxf.end.x,   e.dxf.end.y),
        dxfattribs={"layer": e.dxf.layer, "color": e.dxf.color}
    )

# 内部線
for s, t, layer, color in trimmed_lines:
    new_msp.add_line(s, t, dxfattribs={"layer": layer, "color": color})

new_doc.saveas(OUTPUT_DXF)

# --- レポート ---
print(f"📏 処理前 折り筋合計長 : {length_before:.6f}")
print(f"📏 処理後 折り筋合計長 : {length_after:.6f}")
print(f"📉 削減量              : {length_before - length_after:.6f}")
print(f"📉 削減率              : {(1 - length_after / length_before) * 100:.2f}%")
print(f"✅ '{OUTPUT_DXF}' を出力しました（元プログラム準拠）")

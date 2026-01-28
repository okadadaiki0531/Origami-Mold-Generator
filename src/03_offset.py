import ezdxf
from shapely.geometry import LineString
import math

# =================================================================
# プログラム名: 03_offset.py
# 概要: 折り筋の両側に、凹凸型の溝幅を規定するための平行オフセット線を生成する。
# =================================================================

# ========= 設定 (パラメータ) =========
INPUT_DXF = "data/processed/02_trimmed.dxf"     # 入力：端点トリム済みDXF
OUTPUT_DXF = "data/processed/03_offset.dxf"     # 出力：平行オフセット線追加済みDXF

# 幾何学パラメータ
OFFSET_DIST = 0.5                               # オフセット距離（溝の半径相当） [mm]
# =====================================

doc = ezdxf.readfile(INPUT_DXF)
msp = doc.modelspace()

doc_out = ezdxf.new()
msp_out = doc_out.modelspace()

# レイヤー定義
if "MOUNTAIN_ORIGINAL" not in doc_out.layers:
    doc_out.layers.add("MOUNTAIN_ORIGINAL", color=1)  # 赤
if "VALLEY_ORIGINAL" not in doc_out.layers:
    doc_out.layers.add("VALLEY_ORIGINAL", color=5)    # 青
if "OFFSET_PARALLEL" not in doc_out.layers:
    doc_out.layers.add("OFFSET_PARALLEL", color=2)    # 黄

for e in msp.query("LINE"):
    layer = e.dxf.layer.upper()
    start, end = (e.dxf.start.x, e.dxf.start.y), (e.dxf.end.x, e.dxf.end.y)

    # 元の折り筋としてコピー
    if "MOUNTAIN" in layer:
        msp_out.add_line(start, end, dxfattribs={'layer': "MOUNTAIN_ORIGINAL"})
    elif "VALLEY" in layer:
        msp_out.add_line(start, end, dxfattribs={'layer': "VALLEY_ORIGINAL"})
    else:
        continue

    # 平行オフセットを計算して追加
    line = LineString([start, end])
    dx, dy = end[0]-start[0], end[1]-start[1]
    length = math.hypot(dx, dy)
    if length < 1e-6:
        continue
    nx, ny = -dy/length, dx/length

    p1_offset = (start[0] + nx*OFFSET_DIST, start[1] + ny*OFFSET_DIST)
    p2_offset = (end[0] + nx*OFFSET_DIST, end[1] + ny*OFFSET_DIST)
    p1_offset2 = (start[0] - nx*OFFSET_DIST, start[1] - ny*OFFSET_DIST)
    p2_offset2 = (end[0] - nx*OFFSET_DIST, end[1] - ny*OFFSET_DIST)

    msp_out.add_line(p1_offset, p2_offset, dxfattribs={'layer': "OFFSET_PARALLEL"})
    msp_out.add_line(p1_offset2, p2_offset2, dxfattribs={'layer': "OFFSET_PARALLEL"})

doc_out.saveas(OUTPUT_DXF)
print(f"✅ '{OUTPUT_DXF}' を出力しました。")
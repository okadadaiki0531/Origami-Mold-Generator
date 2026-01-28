import ezdxf
import math
import os
from shapely.geometry import LineString, Point

# =================================================================
# プログラム名: 05_sync.py
# 概要: トリムされたオフセット線に合わせて、元の折り筋（中心線）の端点を同期させる。
# =================================================================

# ========= 設定 (パラメータ) =========
INPUT_DXF  = "data/processed/04_optimized.dxf"    # 入力：交差処理済みDXF
OUTPUT_DXF = "data/processed/05_synced.dxf"       # 出力：同期済みDXF

OFFSET_LAYER_KEY = "OFFSET_PARALLEL"
ORIG_LAYERS = {"MOUNTAIN_ORIGINAL", "VALLEY_ORIGINAL"}

# 幾何判定パラメータ
OFFSET_DIST     = 0.5      # オフセット理論距離
DIST_TOL        = 0.28     # 法線距離の許容誤差
ANGLE_TOL       = math.radians(1.5) 
FULL_KEEP_RATIO = 0.995    # これ以上維持されていればカットしない
SAFETY_SHRINK   = 0.01     # 3Dプリント時の干渉を防ぐ微小短縮
END_SNAP_EPS    = 0.03     # 端点の吸着許容誤差 
MIN_LEN         = 0.0      # 最小線長閾値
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

def to_ls(e):
    return LineString([(e.dxf.start.x, e.dxf.start.y),
                       (e.dxf.end.x,   e.dxf.end.y)])

def orient_like(base, L):
    bs, bt = base.coords[0], base.coords[-1]
    ls, lt = L.coords[0], L.coords[-1]
    d_same = Point(bs).distance(Point(ls)) + Point(bt).distance(Point(lt))
    d_flip = Point(bs).distance(Point(lt)) + Point(bt).distance(Point(ls))
    return L if d_same <= d_flip else LineString([lt, ls])

def normal_distance(off, base):
    return off.interpolate(0.5, normalized=True).distance(base)

def signed_side(off, base):
    a, b = base.coords[0], base.coords[-1]
    p = off.interpolate(0.5, normalized=True)
    return (b[0]-a[0])*(p.y-a[1]) - (b[1]-a[1])*(p.x-a[0])

def project_interval(off, base):
    L = base.length
    s_vals = []
    for P in (off.coords[0], off.coords[-1]):
        s = base.project(Point(P))
        if s < END_SNAP_EPS: s = 0.0
        if s > L - END_SNAP_EPS: s = L
        s_vals.append(s)
    s0, s1 = sorted(s_vals)
    return max(0.0, s0), min(L, s1), L

def shrink_interval(s0, s1, L):
    if s1 - s0 <= 2*SAFETY_SHRINK:
        return s0, s1
    ns0 = s0 + (SAFETY_SHRINK if s0 > 0 else 0)
    ns1 = s1 - (SAFETY_SHRINK if s1 < L else 0)
    return ns0, ns1

def point_on_segment_by_s(a, b, s):
    ab = seg_vec(a,b)
    L = vlen(ab)
    if L < 1e-9: return a
    t = max(0.0, min(1.0, s/L))
    return (a[0] + ab[0]*t, a[1] + ab[1]*t)

# ---- 読み込み ----
doc = ezdxf.readfile(INPUT_DXF)
msp = doc.modelspace()

outer_ents, orig_ents, off_ents = [], [], []
for e in msp.query("LINE"):
    up = e.dxf.layer.upper()
    if OFFSET_LAYER_KEY in up:
        off_ents.append(e)
    elif up in ORIG_LAYERS:
        orig_ents.append(e)
    else:
        outer_ents.append(e)

off_ls  = [(e, to_ls(e)) for e in off_ents]
orig_ls = [(e, to_ls(e)) for e in orig_ents]

# ---- 元折り筋の合計長（参考） ----
total_orig_len = sum(L.length for _, L in orig_ls)

# ---- 新DXF ----
new_doc = ezdxf.new()
for layer in doc.layers:
    if layer.dxf.name not in new_doc.layers:
        new_doc.layers.add(
            layer.dxf.name,
            color=layer.dxf.color,
            linetype=layer.dxf.linetype,
            lineweight=layer.dxf.lineweight
        )
nmsp = new_doc.modelspace()

def add_like(L, ref):
    s, t = L.coords[0], L.coords[-1]
    nmsp.add_line(s, t, dxfattribs={
        "layer": ref.dxf.layer,
        "color": ref.dxf.color
    })

# ---- 外枠・黄色 ----
for e in outer_ents:
    add_like(to_ls(e), e)
for e, L in off_ls:
    add_like(L, e)

# ---- 赤青同期 & 合計長 ----
total_synced_len_geom = 0.0

for o_e, o_L in orig_ls:
    oa, ob = o_L.coords[0], o_L.coords[-1]
    v_o = seg_vec(oa, ob)

    cand = []
    for f_e, f_L in off_ls:
        if angle_between(v_o, seg_vec(*f_L.coords)) > ANGLE_TOL:
            continue
        nd = normal_distance(f_L, o_L)
        if abs(nd - OFFSET_DIST) > DIST_TOL:
            continue
        fL = orient_like(o_L, f_L)
        s0, s1, L = project_interval(fL, o_L)
        overlap = max(0.0, s1 - s0)
        if overlap > 0:
            cand.append((f_e, fL, overlap, signed_side(fL, o_L)))

    if len(cand) < 2:
        continue

    left  = [c for c in cand if c[3] > 0]
    right = [c for c in cand if c[3] <= 0]
    if left and right:
        e1, L1, *_ = max(left,  key=lambda x: x[2])
        e2, L2, *_ = max(right, key=lambda x: x[2])
    else:
        cand.sort(key=lambda x: x[2], reverse=True)
        e1, L1, *_ = cand[0]
        e2, L2, *_ = cand[1]

    s1a, s1b, L = project_interval(L1, o_L)
    s2a, s2b, _ = project_interval(L2, o_L)
    keep_s = max(s1a, s2a)
    keep_t = min(s1b, s2b)

    keep_len = max(0.0, keep_t - keep_s)
    if keep_len <= 0:
        continue

    # ---- 合計長（幾何学的に正しい定義）----
    if keep_len / L >= FULL_KEEP_RATIO:
        total_synced_len_geom += L
        add_like(o_L, o_e)
        continue
    else:
        total_synced_len_geom += keep_len

    # ---- DXF出力用（安全マージン付き）----
    ks, kt = shrink_interval(keep_s, keep_t, L)
    ns = point_on_segment_by_s(oa, ob, ks)
    nt = point_on_segment_by_s(oa, ob, kt)
    add_like(LineString([ns, nt]), o_e)

new_doc.saveas(OUTPUT_DXF)

# ---- 出力 ----
ratio = total_synced_len_geom / total_orig_len if total_orig_len > 1e-9 else 0.0
print("\n--- 結果サマリ（幾何学的定義）---")
print(f"元の折り筋の合計長        : {total_orig_len:.4f} mm")
print(f"処理後の折り筋の合計長    : {total_synced_len_geom:.4f} mm")
print(f"長さの割合（処理後/処理前）: {ratio*100:.2f} %")
print(f"✅ 完了: {OUTPUT_DXF}")
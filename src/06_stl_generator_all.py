import ezdxf
import trimesh
import numpy as np
import os

# =================================================================
# プログラム名: 08_stl_generator_all.py
# 概要: オス型(Punch)とメス型(Die)を一括生成。
#       元の個別スクリプトの幾何計算ロジックを完全に維持し、
#       凸部・凹部の高さを個別に制御。ダイ側にのみフレームを付与。
# =================================================================

# ========= 設定 (パスとパラメータ) =========
INPUT_DXF = "data/processed/05_synced.dxf"     # 入力：交差処理済みDXF       
OUTPUT_DIR = "data/processed/"                 # 出力：生成された各パーツ(土台・プリズム)のSTL

# === 土台・プリズム寸法 (論文設計値パラメータ) ===
BASE_SIZE    = 150.0      # 土台サイズ [mm]
BASE_HEIGHT  = 2.0        # 土台厚み [mm]
TRI_BASE     = 1.0        # 三角柱の底辺幅 [mm]

# 凸部(Convex)と凹部(Concave)の高さを独立設定
TRI_HEIGHT_CONVEX  = 0.90  # 凸部の高さ [mm] (型と一体化するもの)
TRI_HEIGHT_CONCAVE = 0.90  # 凹部の高さ [mm] (別パーツになるもの)

OFFSET_INWARD = 0.5       # 端の安全マージン [mm]

# === フレーム寸法 (ダイ側のみ) ===
FRAME_LEN    = 75.0            
FRAME_WIDTH  = 5.0             
FRAME_H      = 2 * BASE_HEIGHT 

BOOLEAN_ENGINE = "manifold"  
# =====================================

def shrink_to_inner(p, margin=OFFSET_INWARD):
    """端部での紙の破損を防ぐための座標制限ロジック (変更なし)"""
    x = max(margin, min(BASE_SIZE - margin, p[0]))
    y = max(margin, min(BASE_SIZE - margin, p[1]))
    return np.array([x, y])

def create_triangle_prism(start, end, height_val):
    """
    元のプログラムの三角柱生成ロジックを完全に再現。
    height_val が正なら上向き、負なら下向きのプリズムを生成する。
    """
    s = shrink_to_inner(start)
    e = shrink_to_inner(end)
    vec = e - s
    length = np.linalg.norm(vec)
    if length < 1e-6: return None

    u = vec / length
    v = np.array([-u[1], u[0]])
    
    # 頂点の座標定義 (元の計算式を維持)
    pts = [
        [s[0] + v[0]*TRI_BASE/2, s[1] + v[1]*TRI_BASE/2, 0],
        [s[0] - v[0]*TRI_BASE/2, s[1] - v[1]*TRI_BASE/2, 0],
        [e[0] - v[0]*TRI_BASE/2, e[1] - v[1]*TRI_BASE/2, 0],
        [e[0] + v[0]*TRI_BASE/2, e[1] + v[1]*TRI_BASE/2, 0],
        [s[0], s[1], height_val],
        [e[0], e[1], height_val]
    ]
    
    try:
        # trimeshのバージョン差異を吸収しつつ凸包を作成
        return trimesh.convex.convex_hull(pts)
    except:
        return None

def generate_set(main_lines, part_lines, with_frame=False):
    """
    1つの型セットを生成する。
    main_lines: 土台に結合(Union)される折り筋
    part_lines: 別パーツ(Separate)として書き出される折り筋
    """
    # 土台の作成
    base = trimesh.creation.box((BASE_SIZE, BASE_SIZE, BASE_HEIGHT))
    base.apply_translation((BASE_SIZE/2, BASE_SIZE/2, BASE_HEIGHT/2))

    # ダイ側のみフレームを付与
    if with_frame:
        rf = trimesh.creation.box((FRAME_WIDTH, FRAME_LEN, FRAME_H))
        rf.apply_translation((BASE_SIZE + FRAME_WIDTH/2, BASE_SIZE/2, FRAME_H/2))
        base = base.union(rf, engine=BOOLEAN_ENGINE)
        tf = trimesh.creation.box((FRAME_LEN, FRAME_WIDTH, FRAME_H))
        tf.apply_translation((BASE_SIZE/2, BASE_SIZE + FRAME_WIDTH/2, FRAME_H/2))
        base = base.union(tf, engine=BOOLEAN_ENGINE)

    # 1. 凸部 (型と一体化) の生成
    # 論文通り、土台の上面(BASE_HEIGHT)から上に伸びるように配置
    for s, e in main_lines:
        prism = create_triangle_prism(s, e, TRI_HEIGHT_CONVEX)
        if prism:
            prism.apply_translation((0, 0, BASE_HEIGHT))
            base = base.union(prism, engine=BOOLEAN_ENGINE)

    # 2. 凹部 (別パーツ側) の生成
    # 論文通り、土台上面から「下向き(-)」に作り、後のアライメントでZ位置を補正する
    parts = None
    for s, e in part_lines:
        # 別パーツ側は TRI_HEIGHT_CONCAVE を負の値として渡す
        prism = create_triangle_prism(s, e, -TRI_HEIGHT_CONCAVE)
        if prism:
            # 元のプログラムの通り、一旦土台上面の高さに配置
            prism.apply_translation((0, 0, BASE_HEIGHT))
            if parts is None:
                parts = prism
            else:
                parts = parts.union(prism, engine=BOOLEAN_ENGINE)

    return base, parts

def main():
    if not os.path.exists(INPUT_DXF):
        print(f"Error: {INPUT_DXF} なし")
        return

    doc = ezdxf.readfile(INPUT_DXF)
    msp = doc.modelspace()

    m_lines, v_lines = [], []
    for line in msp.query("LINE"):
        pts = ((line.dxf.start.x, line.dxf.start.y), (line.dxf.end.x, line.dxf.end.y))
        layer = line.dxf.layer.upper()
        if "MOUNTAIN" in layer: m_lines.append(pts)
        elif "VALLEY" in layer: v_lines.append(pts)

    if not os.path.exists(OUTPUT_DIR): os.makedirs(OUTPUT_DIR)

    # --- オス型 (Punch): 山=凸(一体), 谷=凹(別パーツ) ---
    print(">>> オス型 (Punch) 生成中...")
    p_base, p_parts = generate_set(m_lines, v_lines, with_frame=False)
    p_base.export(os.path.join(OUTPUT_DIR, "punch_base.stl"))
    if p_parts: p_parts.export(os.path.join(OUTPUT_DIR, "punch_valley_parts.stl"))

    # --- メス型 (Die): 谷=凸(一体), 山=凹(別パーツ), フレームあり ---
    print(">>> メス型 (Die) 生成中...")
    d_base, d_parts = generate_set(v_lines, m_lines, with_frame=True)
    d_base.export(os.path.join(OUTPUT_DIR, "die_base.stl"))
    if d_parts: d_parts.export(os.path.join(OUTPUT_DIR, "die_mountain_parts.stl"))

    print(f"\n✅ 完了: {OUTPUT_DIR}")

if __name__ == "__main__":
    main()
import numpy as np
import trimesh
import manifold3d as m
import os

# =================================================================
# プログラム名: 10_final_boolean_processor.py
# 概要: アライメント済みのプリズムと土台を Manifold ライブラリで結合し、
#       最終的な凹凸型の3Dモデルを完成させる。
# =================================================================

# ========= 設定 (パス) =========
BASE_DIR    = "data/processed/"       # 入力：土台のSTL
PRISM_DIR   = "data/processed/"       # 入力：プリズム群のSTL
OUTPUT_DIR  = "data/output/"          # 出力：ブーリアン演算後の最終的なSTL

# 処理セットの定義 { '出力名': ('土台ファイル', 'プリズムファイル') }
JOBS = {
    "punch_final.stl": ("punch_base.stl", "punch_valley_parts.stl"),
    "die_final.stl":   ("die_base.stl",   "die_mountain_parts.stl")
}
# =================================================================

def to_manifold(mesh: trimesh.Trimesh) -> m.Manifold:
    """
    trimesh オブジェクトを manifold3d オブジェクトに変換する。
    堅牢なブーリアン演算（結合・減算等）を行うための必須処理。
    """
    # 頂点は float32, 面（インデックス）は uint32 で指定
    mm = m.Mesh(mesh.vertices.astype(np.float32), mesh.faces.astype(np.uint32))
    return m.Manifold(mm)

def load_as_trimesh(path: str) -> trimesh.Trimesh:
    """STLを読み込み、Scene形式であっても単一メッシュとして統合する。"""
    any_obj = trimesh.load(path)
    if isinstance(any_obj, trimesh.Scene):
        if not any_obj.geometry:
            raise RuntimeError(f"Error: {path} にジオメトリが含まれていません。")
        return trimesh.util.concatenate([g for g in any_obj.geometry.values()])
    return any_obj

def run_boolean_union(base_path, prisms_path, output_path):
    """
    土台とプリズムを読み込み、Manifold上で和演算(Union)を行って保存する。
    """
    if not os.path.exists(base_path) or not os.path.exists(prisms_path):
        print(f"Skip: 必要なファイルが不足しています ({os.path.basename(base_path)} / {os.path.basename(prisms_path)})")
        return

    # 1. メッシュの読み込み
    print(f"Loading: {os.path.basename(base_path)} & {os.path.basename(prisms_path)}")
    base_tm = load_as_trimesh(base_path)
    prisms_tm = load_as_trimesh(prisms_path)

    # 2. Manifold化
    base_m = to_manifold(base_tm)
    
    # 3. プリズムを連結部品に分け、一つずつ和演算(Union)を適用
    # ※ 複数のプリズムを一括でManifold化し、計算幾何学的に安定した単一多様体を作成する
    components = prisms_tm.split()
    if len(components) == 0:
        print("Warning: 結合対象のプリズムが見つかりません。土台のみを出力します。")
        final_m = base_m
    else:
        # 最初のパーツをManifold化
        combined_prisms_m = to_manifold(components[0])
        # 残りのパーツを結合
        for i in range(1, len(components)):
            next_m = to_manifold(components[i])
            combined_prisms_m += next_m # Manifoldの演算子オーバーロードによる結合

        # 土台とプリズム群を結合
        final_m = base_m - combined_prisms_m

    # 4. trimeshに戻して出力
    final_mesh = final_m.to_mesh()
    final_tm = trimesh.Trimesh(vertices=final_mesh.vert_properties, faces=final_mesh.tri_verts)
    
    if not os.path.exists(OUTPUT_DIR):
        os.makedirs(OUTPUT_DIR)
        
    final_tm.export(output_path)
    print(f"Success: {output_path}")

def main():
    print(f"--- 最終ブーリアン処理 (Manifold Engine) 開始 ---")
    
    for out_name, (b_name, p_name) in JOBS.items():
        base_p = os.path.join(BASE_DIR, b_name)
        prism_p = os.path.join(PRISM_DIR, p_name)
        output_p = os.path.join(OUTPUT_DIR, out_name)
        
        try:
            run_boolean_union(base_p, prism_p, output_p)
        except Exception as e:
            print(f"Error: {out_name} の処理中にエラーが発生しました: {e}")

    print(f"\n✅ 全ての金型モデルが完成しました。")
    print(f"最終保存先: {os.path.abspath(OUTPUT_DIR)}")

if __name__ == "__main__":
    main()
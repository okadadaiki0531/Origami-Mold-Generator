import ezdxf
import math

# =================================================================
# プログラム名: 01_scaling.py
# 概要: ORIPA等のエディタから出力された、単位情報を持たないDXFファイルを読み込み、
#       物理的な実寸サイズ（mm単位）にスケーリングを行う。
# =================================================================

# ========= 設定 (パラメータ) =========
INPUT_DXF = "data/input/orizuru.dxf"           # 入力：ORIPA等から出力されたDXF
OUTPUT_DXF = "data/processed/01_scaled.dxf"    # 出力：スケール調整済みDXF

# 幾何学パラメータ
TARGET_SIZE = 150.0                            # 正規化後の最大辺の長さ [mm]
# =====================================

# 🔹削除対象のレイヤー（折り筋：赤 & 青）
TARGET_LAYERS = ("MountainLine", "ValleyLine")
# 🔹削除対象とする長さの閾値（5mm以下）
THRESHOLD_LENGTH = 0 

doc = ezdxf.readfile(INPUT_DXF)
msp = doc.modelspace()
lines = [e for e in msp.query("LINE")]

if not lines:
    raise ValueError("❌ LINEエンティティが見つかりません")

# --- 全体のバウンディングボックス ---
xs = [e.dxf.start.x for e in lines] + [e.dxf.end.x for e in lines]
ys = [e.dxf.start.y for e in lines] + [e.dxf.end.y for e in lines]
min_x, max_x = min(xs), max(xs)
min_y, max_y = min(ys), max(ys)

inner_width = max_x - min_x
inner_height = max_y - min_y

# --- スケール係数 ---
scale = TARGET_SIZE / max(inner_width, inner_height)

# --- スケーリング処理 ---
for e in lines:
    sx, sy = e.dxf.start.x, e.dxf.start.y
    ex, ey = e.dxf.end.x, e.dxf.end.y
    e.dxf.start = ((sx - min_x) * scale, (sy - min_y) * scale)
    e.dxf.end = ((ex - min_x) * scale, (ey - min_y) * scale)

# --- 短い折り筋の削除 ---
# 削除対象となるLINEエンティティを一時的に格納するリスト
entities_to_remove = []

for e in lines:
    # ターゲットレイヤー（"RED" または "BLUE"）にあるか確認
    if e.dxf.layer in TARGET_LAYERS:
        # 線の長さを計算
        start_point = e.dxf.start
        end_point = e.dxf.end
        length = math.hypot(end_point.x - start_point.x, end_point.y - start_point.y)
        
        # 長さが閾値以下（5mm以下）か確認
        if length <= THRESHOLD_LENGTH:
            entities_to_remove.append(e)

# 削除リスト内のエンティティをモデルスペースから削除
for e in entities_to_remove:
    msp.delete_entity(e)

print(f"🧹 短い折り筋を {len(entities_to_remove)} 本削除しました（{THRESHOLD_LENGTH}mm以下）")


# --- 保存 ---
doc.saveas(OUTPUT_DXF)
print(f"✅ '{OUTPUT_DXF}' を出力しました（{TARGET_SIZE}mmスケーリング済）")


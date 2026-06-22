# Indoor Trajectory Studio — 室內 3D 軌跡規劃

用 **動作捕捉 (OptiTrack)** 做室內非 GPS 定位，讓 **ArduPilot Copter** 多軸無人機在
**5×5×3 m** 捕捉空間內飛出 5 種指定軌跡，並在飛行中自由變化高度，輸出可餵給
**VIO / 預測模型** 的測試資料。

軌跡輸出格式對齊 [aeroplan-studio](https://github.com/nfu64967512/aeroplan-studio)
的 **QGC WPL 110 `.waypoints`**（與 Mission Planner / QGroundControl 相容）。

| 軌跡 | 說明 |
|---|---|
| Reciprocate 往返 | 沿 X 來回 (去/回兩條平行線) |
| Rectangle 矩形 | 矩形周界 |
| Figure eight 8 字 | 水平 8 字 (Gerono lemniscate)，原點交叉 |
| Circle 圓形 | 等半徑圓 |
| Zigzag 鋸齒 | 沿 X 前進、Y 上下對角，折返閉合 |

所有軌跡都疊加 **垂直高度調變**（sine / 三角波 / 平滑亂數）成為真 3D；圈數自動調整，
讓 **純飛行工時 ≥ 200 s（目標 240~300 s）**。

---

## 安裝

```powershell
cd C:\Users\admin\Documents\indoor_traj_studio
python -m venv venv
venv\Scripts\activate
pip install -r requirements.txt
```

需求：Python ≥ 3.10、PyQt6、numpy、matplotlib、pymavlink、PyYAML。

---

## 快速開始

### GUI

```powershell
python main.py
```

左欄選軌跡 → 右欄調參數 → 按「產生 / 預覽」看 3D 軌跡與統計（工時 / 長度 / 速度 /
高度範圍 / 航點數 / 安全檢查）→ 用工具列匯出 `.waypoints` / `CSV` / `PNG`，
或「連線並飛行 (GUIDED)」。

### CLI（headless）

```powershell
python main.py --cli list                         # 列出軌跡與可用盒
python main.py --cli preview circle               # 存 3D 預覽 PNG
python main.py --cli export all                   # 匯出 5 種軌跡 (.waypoints + csv)
python main.py --cli export circle --formats waypoints,csv,plan,png
python main.py --cli fly circle                   # GUIDED 乾跑 (不解鎖)
python main.py --cli fly circle --confirm         # GUIDED 真的起飛 (謹慎!)
```

輸出預設在 `output/`。自訂設定：`--config my.yaml`（深層覆寫 `config/default.yaml`）。

---

## 輸出格式

- **`.waypoints` (QGC WPL 110) — 雙通道**。序列：`HOME → TAKEOFF → DO_CHANGE_SPEED →
  NAV_WAYPOINT / NAV_SPLINE_WAYPOINT × N → LAND/RTL`。欄位排列與 aeroplan-studio
  `mission/waypoint.py` 一致；室內精度需求高，故 lat/lon 用 **8 位小數 (~1.1 mm)**。
  匯出時一次產生兩個檔：
  - **`<軌跡>.waypoints` (高精度)** — 依 `point_spacing` 取樣，最忠實還原形狀與高度起伏，
    給分析 / 模擬 / 對照用 (點數可能很多)。
  - **`<軌跡>_compact.waypoints` (精簡 / 上飛控)** — 保證 **總任務項 ≤ `fc_budget`(預設 650)**，
    確保寫得進飛控；用等弧長重取樣壓到預算內。若高精度版本來就 ≤ 預算，兩檔相同。
- **`.csv`** — 全程時間序列 ground truth：`t, x_e,y_n,z_u, vx,vy,vz, yaw_deg,
  north,east,down, lat,lon,rel_alt`（ENU + NED + WGS84），20 Hz。給 VIO / 預測模型用。

---

## 兩種在 ArduPilot 上飛的方式

### A) AUTO（上傳 `.waypoints`）
用 Mission Planner 載入 **`output/<pattern>_compact.waypoints`**（已壓到 ≤650 項，確保寫得進
飛控）→ 上傳 → 切 AUTO。需要最高保真的對照資料才用 `<pattern>.waypoints`（高精度版）。
直線軌跡用一般航點，**曲線 (圓/8字) 用 SPLINE 航點** 較平滑。
> 注意：AUTO 對小空間曲線會有「切角」與接受半徑限制；要最平滑請用 B)。

### B) GUIDED 即時串流（推薦給曲線）
`runner/guided_runner.py` 以 ~20 Hz 串流 `SET_POSITION_TARGET_LOCAL_NED`
（`MAV_FRAME_LOCAL_NED`，ENU→NED：N=y, E=x, D=−z），流程：
`GUIDED → arm → takeoff → 平滑接近起點 → 串流軌跡 → LAND`。曲線最平滑、不受切角影響。
Ctrl+C 會切 LAND。

---

## 室內非 GPS / 定位整合（重點）

**本程式不含 mocap→飛控 橋接**（你已有，例如 `vision_to_mavros` 或自製 NatNet 橋接）。
以下為飛控端「外部定位」對照參數（ArduCopter 4.x，OptiTrack/Vicon 非 GPS 導航；
請依你既有橋接微調）：

```
AHRS_EKF_TYPE = 3        # 用 EKF3
EK3_ENABLE    = 1
EK2_ENABLE    = 0
GPS_TYPE      = 0        # 無 GPS (走 VISION_POSITION_ESTIMATE)
EK3_SRC1_POSXY = 6       # ExternalNav
EK3_SRC1_VELXY = 6       # ExternalNav (有送速度才設)
EK3_SRC1_POSZ  = 6       # ExternalNav (或 1=Baro)
EK3_SRC1_YAW   = 6       # ExternalNav (mocap 提供 yaw)
VISO_TYPE      = 依你的橋接 (raw VISION_POSITION_ESTIMATE 通常可不設)
COMPASS_USE    = 0       # 若完全用 mocap yaw
```

橋接需先送 `SET_GPS_GLOBAL_ORIGIN`（與 `SET_HOME_POSITION`）設定 EKF 原點，EKF 才會
輸出本地位置；位置訊息建議 ≥ 10 Hz（EKF 至少需 4 Hz）。

**座標對齊（很重要）**
- **GUIDED (B)**：設點用 `LOCAL_NED`，相對 EKF 原點。只要 **房間 (mocap) 原點 = EKF 原點**，
  軌跡就會落在正確的房間座標，免設經緯度。
- **AUTO (A)**：航點是繞 `config` 的假原點 `origin_lat/origin_lon` 換算的經緯度，
  因此請把 `origin_lat/origin_lon` 設成 **與橋接 `SET_GPS_GLOBAL_ORIGIN` 相同的經緯度**，
  AUTO 軌跡才會對應到正確房間位置。

---

## 用 SITL 測試（不接真機）

1. 啟動 ArduCopter SITL（Mission Planner 內建或 `sim_vehicle.py -v ArduCopter`），
   預設 `tcp:127.0.0.1:5760`。
2. 設好上述外部定位參數（SITL 也可灌 mocap/假定位來源）。
3. 乾跑檢查連線：`python main.py --cli fly circle`
4. 實際飛：`python main.py --cli fly circle --confirm`
   或在 GUI 按「連線並飛行 → 真的起飛」。
5. AUTO 比對：把 `output/circle.waypoints` 上傳 SITL 切 AUTO。

---

## 安全須知

- `--confirm` / 「真的起飛」才會解鎖飛行；其餘為乾跑。飛行前確認 **場地淨空、設安全圍籬**。
- 內建安全檢查：軌跡超出安全盒、超速、工時不足、航點數過多都會擋下或警告。
- 預設安全邊界：離牆 0.5 m、離地/天花板 0.6 m（5×5×3 → 可用 4×4×1.8 m，z∈0.6~2.4）。

---

## 設定檔（`config/default.yaml`）

`volume`（空間）、`margin`（安全邊界）、`flight`（速度/工時/圈數）、`altitude`（高度調變）、
`yaw`（朝向）、`waypoints`（匯出/假原點/間距/SPLINE）、`guided`（連線/串流）、
`patterns`（各軌跡形狀微調）。GUI 可即時改並「儲存設定」。

## 專案結構

```
core/        幾何、軌跡、圖形(patterns)、高度、工時、安全、planner
io_export/   .waypoints / csv 匯出
runner/      GUIDED 即時串流 (pymavlink)
ui/          PyQt6 GUI + 3D 預覽
viz.py       共用 matplotlib 3D 繪圖
cli.py       命令列
tests/       smoke.py 核心煙霧測試
```

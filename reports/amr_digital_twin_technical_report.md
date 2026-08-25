# 自駕車數位孿生技術報告
## Isaac Sim × ROS2：AMR 感知、定位建圖與自主導航系統實作

**專案期間**：2026年8月
**開發環境**：NVIDIA Isaac Sim 4.5、ROS2 Humble、RTAB-Map、Nav2
**機器人平台**：Nova Carter（差速驅動 AMR）
**測試場景**：Simple_Warehouse 倉儲場景

---

## 摘要

本報告記錄在 Isaac Sim 中建立一套完整自駕車數位孿生（Digital Twin）系統的完整實作過程，涵蓋感測器 Action Graph 設計、ROS2 Bridge 串接、RTAB-Map SLAM 建圖與定位、Nav2 自主導航整合，以及過程中遭遇的所有關鍵問題與對應解法。最終系統達成的里程碑為：使用者於 Rviz2 下達目標位置，AMR 能全自動完成路徑規劃、避障、抵達目標，perception、localization、navigation 三層完整閉環運作。

---

## 目錄

1. [專案背景與目標](#1-專案背景與目標)
2. [系統架構總覽](#2-系統架構總覽)
3. [機器人資產探索方法論](#3-機器人資產探索方法論)
4. [六張核心 Action Graph 設計與實作](#4-六張核心-action-graph-設計與實作)
5. [SLAM 建圖與定位（RTAB-Map）](#5-slam-建圖與定位rtab-map)
6. [自主導航系統（Nav2）](#6-自主導航系統nav2)
7. [除錯歷程與關鍵問題解決](#7-除錯歷程與關鍵問題解決)
8. [里程計感測融合（EKF）設計](#8-里程計感測融合ekf設計)
9. [達成之里程碑](#9-達成之里程碑)
10. [已知限制與未來工作](#10-已知限制與未來工作)
11. [附錄：指令與參數速查表](#11-附錄指令與參數速查表)

---

## 1. 專案背景與目標

本專案的目標是在 Isaac Sim 中建立一套完整的 AMR（Autonomous Mobile Robot）數位孿生系統，驗證從感測器資料擷取、即時定位建圖（SLAM）、到自主導航規劃的完整技術鏈路，作為後續 Sim-to-Real 轉移的基礎驗證平台。

系統需求拆解為三個層次：

1. **感知層（Perception）**：光達（Lidar）、相機（Camera）、慣性測量單元（IMU）的資料擷取與 ROS2 發布
2. **定位建圖層（Localization/Mapping）**：以感知層資料建立環境地圖，並在既有地圖中持續定位
3. **導航層（Navigation）**：依據地圖與即時定位，規劃並執行從當前位置到目標位置的路徑

---

## 2. 系統架構總覽

### 2.1 整體資料流

```
┌─────────────────────────────────────────────────────────────┐
│                      Isaac Sim (感知層)                       │
│  ROS2_clock ── ROS2_lidar ── ROS2_camera ── ROS2_imu          │
│  ── ROS2_odom_tf ── ROS2_control                              │
└───────────────────────────┬─────────────────────────────────┘
                             │ ROS2 topics (經 ROS2 Bridge)
                             ▼
┌─────────────────────────────────────────────────────────────┐
│              pointcloud_to_laserscan（3D→2D 降維）              │
└───────────────────────────┬─────────────────────────────────┘
                             ▼
┌─────────────────────────────────────────────────────────────┐
│                   RTAB-Map（SLAM 建圖／定位）                    │
│         Mapping 模式 ←→ Localization 模式                      │
└───────────────────────────┬─────────────────────────────────┘
                             │ /map (OccupancyGrid)
                             ▼
┌─────────────────────────────────────────────────────────────┐
│                      Nav2（路徑規劃與控制）                       │
│    global_costmap / local_costmap / planner / controller      │
└───────────────────────────┬─────────────────────────────────┘
                             │ /cmd_vel
                             ▼
                Isaac Sim ROS2_control（驅動輪子）
```

### 2.2 關鍵架構決策：純 Lidar SLAM，不依賴相機

專案初期曾嘗試 RGB-D + Lidar 融合的 SLAM 架構，但實測後改為**純 2D Lidar 架構**。原因：

- RGB-D 路徑涉及大量額外變因：相機 Frame ID 對齊、RGB/Depth 時間同步、Render Product 渲染負載
- 相機的 `ROS2 Camera Helper`／`ROS2 Camera Info Helper` 節點官方預設 `Frame Id` 是 `sim_camera`，與 TF 樹裡實際的 prim 名稱不一致，需額外手動對齊
- 純 Lidar 架構把 SLAM 品質的變因收斂到單一參數：3D 點雲降維成 2D 掃描時的「高度切片範圍」，除錯效率顯著提升

因此最終架構為：Lidar → `pointcloud_to_laserscan` 降維 → RTAB-Map（純 2D scan-based SLAM）。

### 2.3 開發環境注意事項

| 項目 | 說明 |
|---|---|
| Python 環境隔離 | ROS2（Humble）使用 system Python，Isaac Sim 使用自帶 runtime，兩者皆不進 conda，避免 DDS 發現機制與 rclpy import 錯誤 |
| ROS_DOMAIN_ID | 團隊內約定固定數值，且 Isaac Sim 內 `ROS2 Context` 節點的 `Domain Id` 手動填入相同值（不依賴環境變數，因 Isaac Sim process 啟動時讀取的環境變數是啟動當下的舊值） |
| 網域隔離 | 同一內網若無 Domain 隔離，任意機器皆會互相收到彼此的 ROS2 topic，需特別留意 |

---

## 3. 機器人資產探索方法論

在建立任何 Action Graph 之前，必須先確認機器人 USD 資產裡實際存在哪些可用的感測器與關節結構，**不能依賴資產名稱或型號的先驗假設**。

### 3.1 USD 基礎概念

| 概念 | 說明 |
|---|---|
| Stage | 目前開啟場景的合成後最終結果 |
| Layer | 實際存在硬碟上的 `.usd`/`.usda` 檔案，可被 reference/sublayer 疊加 |
| Prim | Stage 裡的一個節點（Xform、Mesh、Camera 等型別） |
| Applied API Schema | 附加在 Prim 上的功能性屬性（如 `RigidBodyAPI`、`ArticulationRootAPI`），型別本身不代表功能，功能是「掛」上去的 |

### 3.2 標準探索流程

```python
import omni.usd
from pxr import UsdPhysics, UsdGeom, Usd

stage = omni.usd.get_context().get_stage()

# 完整遞迴列出樹狀結構，建立全貌認知
def print_full_tree(prim_path, depth=0, max_depth=6):
    prim = stage.GetPrimAtPath(prim_path)
    print("  " * depth + f"{prim.GetPath()} - {prim.GetTypeName()}")
    for child in prim.GetAllChildren():
        print_full_tree(child.GetPath(), depth + 1, max_depth)

# 篩出真正的 Camera 型別 prim（不依賴名稱）
cameras = [p.GetPath() for p in Usd.PrimRange(stage.GetPrimAtPath(robot_root))
           if p.GetTypeName() == "Camera"]

# 找 Articulation Root（Articulation Controller 的 Robot Path 依據）
roots = [p.GetPath() for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
```

### 3.3 本專案實際案例

以本專案使用的 Nova Carter 資產為例（僅作為範例說明方法論的應用，非通用結論）：

- 資產原生的 `chassis_link/Carter_Sen_Pos_Ctrl_Doc/` 底下的 `hawk`、`RPLidar_S2E_02`、`XT32` 等 prim 經型別檢查後確認只是 `Xform`／`Mesh`，**沒有掛任何感測器 API schema，純粹是外觀佔位**，不能直接使用
- 另外手動從 Asset Browser 加入一顆 RealSense D455（`rsd455`），確認是完整功能版，內部包含：
  ```
  Camera_Pseudo_Depth              - Camera（深度）
  Camera_OmniVision_OV9782_Color   - Camera（RGB彩色）
  Camera_OmniVision_OV9782_Left/Right - Camera（立體視覺）
  Imu_Sensor                        - IsaacImuSensor（內建IMU）
  ```
- Lidar 因原生資產無可用感測器，改以 `IsaacSensorCreateRtxLidar` 指令自建，並用 world→local 座標轉換精確定位到參考位置（外觀模型 `XT32` 的位置）

### 3.4 自建感測器的座標定位方法（world → local 轉換）

```python
def world_to_local(world_translate, world_quat, parent_path):
    """世界座標轉換成相對於 parent 的 local 座標，此步驟不可省略"""
    parent_prim = stage.GetPrimAtPath(parent_path)
    parent_world_matrix = UsdGeom.Xformable(parent_prim).ComputeLocalToWorldTransform(0)
    parent_world_inv = parent_world_matrix.GetInverse()

    world_matrix = Gf.Matrix4d()
    world_matrix.SetRotate(Gf.Rotation(world_quat))
    world_matrix.SetTranslateOnly(Gf.Vec3d(world_translate))

    local_matrix = world_matrix * parent_world_inv
    return local_matrix.ExtractTranslation(), local_matrix.ExtractRotationQuat()
```

**關鍵教訓**：世界座標不能直接寫入子 prim 的 local transform 欄位，否則父層 transform 會被疊加兩次，造成座標值規律性加倍偏移。

---

## 4. 六張核心 Action Graph 設計與實作

### 4.0 Action Graph 的兩種線

| 類型 | 外觀 | 意義 |
|---|---|---|
| 執行流（Exec） | 白色三角形接頭 | 順序控制，不帶資料，推動整張圖運作的時脈 |
| 資料流（Data） | 彩色圓形接頭 | 數值傳遞，不會觸發任何動作 |

所有圖皆以 `On Playback Tick` 為觸發源，`ROS2 Context`／`ROS2 QoS Profile` 為靜態設定資料，接進各發布/訂閱節點。

### 4.1 Graph 1：ROS2_clock

**目的**：發布 `/clock`，統一所有節點的 timestamp 基準，必須最先建立。

| 節點 | 型別 |
|---|---|
| On Playback Tick | `omni.graph.action.OnPlaybackTick` |
| ROS2 Context | `isaacsim.ros2.bridge.ROS2Context` |
| ROS2 QoS Profile | `isaacsim.ros2.bridge.ROS2QoSProfile` |
| Isaac Read Simulation Time | `isaacsim.core.nodes.IsaacReadSimulationTime` |
| ROS2 Publish Clock | `isaacsim.ros2.bridge.ROS2PublishClock` |

接線：`Tick → PublishClock.execIn`；`Context/QoS/SimTime → PublishClock` 對應輸入。

### 4.2 Graph 2：ROS2_odom_tf（定位地基）

**目的**：發布 `/odom` 數值訊息、動態 TF（`odom→base_link`）、靜態 TF（車體→各感測器）。

| 節點 | 型別 | 作用 |
|---|---|---|
| Isaac Compute Odometry Node | `isaacsim.core.nodes.IsaacComputeOdometry` | 依 chassis prim 位移計算里程計 |
| ROS2 Publish Odometry | `isaacsim.ros2.bridge.ROS2PublishOdometry` | 發布 `/odom` |
| ROS2 Publish Raw Transform Tree | `isaacsim.ros2.bridge.ROS2PublishRawTransformTree` | 發布**動態**TF，吃手動數值輸入 |
| ROS2 Publish Transform Tree | `isaacsim.ros2.bridge.ROS2PublishTransformTree` | 發布**靜態**TF，自動走訪 `Parent Prim → Target Prims` |

**關鍵接線**（本專案實際踩過的坑）：`ComputeOdom.outputs:position → PublishRawTF.inputs:translation`、`ComputeOdom.outputs:orientation → PublishRawTF.inputs:rotation` 這兩條線若沒接，節點仍會持續執行、發布 identity transform 不會報錯，車體會呈現「定在原地」的假象。

**靜態 TF 的 `Target Prims`** 必須包含所有感測器 prim（Lidar、Camera、IMU），缺漏會導致對應感測器的 TF 查詢失敗。

### 4.3 Graph 3：ROS2_lidar

**目的**：發布 `sensor_msgs/PointCloud2`。

| 節點 | 型別 |
|---|---|
| Isaac Run One Simulation Frame | `isaacsim.core.nodes.IsaacRunOneSimulationFrame` |
| Isaac Create Render Product | `isaacsim.core.nodes.IsaacCreateRenderProduct` |
| ROS2 RTX Lidar Helper | `isaacsim.ros2.bridge.ROS2RtxLidarHelper` |

`Camera Prim` 欄位（雖然叫此名稱）填入 Lidar prim 路徑，因 RTX Lidar 底層共用渲染管線機制。

**注意**：發布出來的 `frame_id`（如 `sim_lidar`）不一定等於填入的 prim 名稱，需以 `ros2 topic echo` 實際輸出為準。

### 4.4 Graph 4：ROS2_camera

**目的**：發布 RGB／Depth 影像與相機內參。

| 節點 | 型別 |
|---|---|
| ROS2 Camera Helper | `isaacsim.ros2.bridge.ROS2CameraHelper` |
| ROS2 Camera Info Helper | `isaacsim.ros2.bridge.ROS2CameraInfoHelper` |

**關鍵限制**：多顆相機**必須各自獨立**一個 `Isaac Create Render Product`，絕不能共用，否則多個 topic 會輸出同一張畫面。`Frame Id` 官方預設值為 `sim_camera`，需手動對齊 TF 樹裡實際 prim 名稱。

### 4.5 Graph 5：ROS2_imu

| 節點 | 型別 |
|---|---|
| Isaac Read IMU Node | `isaacsim.sensors.physics.IsaacReadIMU` |
| ROS2 Publish Imu | `isaacsim.ros2.bridge.ROS2PublishImu` |

`IMU Prim` 需為真正掛載 `IsaacImuSensor` schema 的 prim。驗證：車體靜止時 `linear_acceleration.z ≈ 9.8`，其餘軸 ≈ 0。

### 4.6 Graph 6：ROS2_control（cmd_vel → 輪子）

| 節點 | 型別 |
|---|---|
| ROS2 Subscribe Twist | `isaacsim.ros2.bridge.ROS2SubscribeTwist` |
| Differential Controller | `isaacsim.robot.wheeled_robots.DifferentialController` |
| Isaac Articulation Controller | `isaacsim.core.nodes.IsaacArticulationController` |

**必要參數**（皆須實測量取，不可估計）：
- `Wheel Radius`：用輪子 bounding box 的 z 軸範圍量測
- `Wheel Distance`：量測左右輪中心點距離
- `Robot Path`：必須是帶 `PhysicsArticulationRootAPI` 的 prim 路徑，絕不能空白
- `Joint Names`：陣列，順序須與 `Differential Controller` 輸出的 `velocityCommand` 陣列順序完全一致（慣例為 `[left, right]`）

**本專案實際發生過的隱蔽 bug**：兩個 `Get Array Index` 節點被誤設成同一個 index（皆為0），導致左右輪拿到相同速度指令，車輛表現為方向錯亂或無法轉彎，此類錯誤不會產生任何錯誤訊息，僅能透過逐一列印節點屬性值才能發現。

---

## 5. SLAM 建圖與定位（RTAB-Map）

### 5.1 3D 點雲降維為 2D LaserScan

```bash
ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args \
  -r cloud_in:=/front_3d_lidar/lidar_points \
  -r scan:=/scan_3d \
  -p use_sim_time:=true \
  -p target_frame:=chassis_link \
  -p min_height:=0.3 -p max_height:=1.5 \
  -p angle_min:=-3.14159 -p angle_max:=3.14159 \
  -p angle_increment:=0.01745 \
  -p range_min:=0.1 -p range_max:=50.0 \
  -p use_inf:=true
```

**高度切片範圍的選擇原則**：範圍過窄（如僅 0.3~0.7m）僅能截取障礙物局部，輪廓斷續不連貫；範圍過廣則容易混入地面雜訊或懸空物體。實測建議以 `0.3~1.5m` 為起點，涵蓋大多數貨架垂直支撐柱與牆面的連貫區間，並以 `ros2 topic echo /scan_3d --once` 檢視 `ranges` 陣列是否在障礙物附近顯示合理短距離值來校準。

### 5.2 建圖模式（Mapping）

```bash
ros2 launch rtabmap_launch rtabmap.launch.py \
    rtabmap_args:="--delete_db_on_start --Grid/Sensor 0 --Grid/3D false --Grid/RangeMax 0" \
    depth:=false subscribe_rgb:=false \
    subscribe_scan:=true scan_topic:=/scan_3d subscribe_scan_cloud:=false \
    odom_topic:=/odom frame_id:=chassis_link approx_sync:=true \
    use_sim_time:=true rtabmap_viz:=true \
    visual_odometry:=false icp_odometry:=false \
    map_topic:=/map
```

`visual_odometry:=false, icp_odometry:=false` 使系統完全依賴 wheel odometry 為運動來源。建圖過程須讓車輛完整繞行可通行區域，並刻意繞回起點觸發 loop closure。**建圖過程中不可任意中斷重啟**——每次不完整的中斷都會在資料庫中留下新的、座標系不連續的 Map ID，混雜多個 Map ID 的資料庫會導致地圖顯示錯位且難以修復，唯一解法是整個重建。

正常收工需等待 Console 顯示 `Saving database/long-term memory... done!` 才代表地圖確實寫入完整。

### 5.3 定位模式（Localization）

```bash
ros2 launch rtabmap_launch rtabmap.launch.py \
    localization:=true \
    rtabmap_args:="--Grid/Sensor 0 --Grid/3D false --Grid/RangeMax 0" \
    depth:=false subscribe_rgb:=false \
    subscribe_scan:=true scan_topic:=/scan_3d subscribe_scan_cloud:=false \
    odom_topic:=/odom frame_id:=chassis_link approx_sync:=true \
    use_sim_time:=true rtabmap_viz:=true \
    visual_odometry:=false icp_odometry:=false \
    map_topic:=/map
```

**唯一差異**：加入 `localization:=true`，不加 `--delete_db_on_start`（延續使用既有地圖）。啟動後須確認 `ros2 param get /rtabmap/rtabmap Mem/IncrementalMemory` 為 `false`。

**初始定位收斂**：定位模式啟動後需要一段收斂過程，判斷依據為 `ros2 topic echo /rtabmap/localization_pose` 的 covariance 值——正常應為小數值（如 0.01~0.5），出現 `9999.0` 代表完全未收斂。若未收斂，需以 Rviz2 的 `2D Pose Estimate` 或手動發布 `initialpose` 給予接近真實位置的初始猜測強制收斂。

---

## 6. 自主導航系統（Nav2）

### 6.1 Base Frame 名稱對齊

Nav2 官方預設 params 檔案中所有位置皆假設 base frame 名稱為 `base_link`，須依實際系統設定全域取代：

```bash
cp /opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml ~/nav2_params_custom.yaml
sed -i 's/base_link/chassis_link/g' ~/nav2_params_custom.yaml
```

### 6.2 地圖 Topic 對齊（本專案除錯耗時最久的問題）

RTAB-Map 與 Nav2 的 `map_topic` 參數必須完全一致的字串，否則 `ros2 topic info /map -v` 會顯示 `Publisher count: 0`，Nav2 的 costmap 會卡在極小的初始化預設尺寸（如 4.98×4.98 公尺），且車體會被持續判定為「out of bounds」。此現象容易被誤判為定位或地圖本身的問題，實際上只是兩端 topic 命名不一致。

### 6.3 啟動

```bash
ros2 launch nav2_bringup navigation_launch.py \
    use_sim_time:=true \
    params_file:=/home/dododog/nav2_params_custom.yaml
```

待 Console 顯示 `Managed nodes are active` 代表所有 lifecycle node 成功啟動。

### 6.4 導航測試

於 Rviz2 使用 `2D Goal Pose` 工具設定目標點，驗證：
- `/plan` topic 生成有效路徑
- `/cmd_vel` 由 Nav2 controller_server 持續發布（而非手動殘留指令）
- 車體實際朝目標移動並能繞過障礙物

---

## 7. 除錯歷程與關鍵問題解決

以下依故障現象整理，為本專案實際遭遇並解決的問題：

| 現象 | 根本原因 | 解決方式 |
|---|---|---|
| 車子完全不動 | `Get Array Index` 索引重複；`Articulation Controller` 的 `robotPath` 為空字串；手動殘留 `targetVelocity` 值與 Action Graph 命令衝突 | 逐一列印節點屬性值核對；確認 Robot Path 非空；歸零手動殘留設定 |
| 車體被 SLAM/Nav2 判定「定在原地」 | Compute Odometry 的輸出未接到 Raw Transform Tree 的 translation/rotation 輸入 | 補上該兩條連線 |
| TF 報 `frame does not exist` | Camera/Lidar Helper 節點的 `Frame Id` 欄位與 TF 樹裡的 child_frame_id 是兩套獨立設定，未手動對齊 | 用實際 `ros2 topic echo` 輸出核對兩者，手動改一致 |
| `/map` 或 costmap `Publisher count: 0` | RTAB-Map 與 Nav2 兩端 `map_topic` 參數不一致 | 統一兩端字串 |
| Costmap 邊界異常（如 4.98×4.98） | 同上，`/map` 未對齊導致 costmap 卡在初始化預設值 | 同上 |
| `localization_pose` covariance 持續 9999 | 定位從未收斂，通常因初始猜測與地圖差異過大，或當前區域掃描特徵不足 | 靠近特徵豐富區域重新以 `2D Pose Estimate` 強制收斂 |
| 地圖顯示錯位、持續跳動 | 資料庫因多次中斷重啟混雜了多個不連續 Map ID | 用 `rtabmap-databaseViewer` 確認後捨棄重建；或誤用 mapping 模式做導航（loop closure 持續優化地圖，導致目標點座標失準），改用 localization 模式 |
| Isaac Sim 無預警 Segmentation fault | Console 顯示 `Duplicate joint name 'FixedJoint' in articulation metatype`，疑似機器人資產本身命名重複的 joint 在長時間運行後觸發底層記憶體問題 | 重啟後確認場景與 Action Graph 存檔完整；列為待根治的資產結構問題 |
| Camera/Lidar topic 頻率不穩定 | GPU 渲染負載過重，非 Graph 邏輯問題 | 先確認 `/clock` 本身是否同樣不穩定以排除系統性負載問題；切換輕量渲染模式 |
| 鍵盤遙控無反應 | Isaac Sim 全螢幕 3D 應用程式攔截系統層級鍵盤事件 | 改用 `ros2 topic pub -1` 手動分段指令或自動巡邏腳本 |
| apt update 報 Signed-By 衝突 | 新式 `.sources` 與舊式 `.list` 兩份定義同一 repo 並存 | 僅保留官方自動管理的 `.sources` |

---

## 8. 里程計感測融合（EKF）設計

為提升 sim-to-real 轉移後的里程計穩健度，規劃導入 `robot_localization` 套件進行感測融合，設計原則如下：

**分層架構**：EKF #1（局部）僅融合連續、高頻的來源（wheel odometry + IMU），輸出 `/odometry/filtered` 供下游平滑使用；若 SLAM 系統本身已管理 `map→odom` TF，則不額外疊加 EKF #2，避免重複處理絕對定位修正造成的跳動。

**判斷準則**：純模擬、地面平坦、輪子不打滑的環境可暫緩此步驟；準備 sim-to-real 轉移或平台里程計雜訊明顯時建議導入。**EKF 非萬用解法**——若定位發散根因為掃描特徵不足，融合里程計無法解決 SLAM 比對階段的問題。

---

## 9. 達成之里程碑

系統最終達成以下驗收標準：

- ✅ 六張核心 Action Graph（Clock、Odometry+TF、Lidar、Camera、IMU、Control）皆通過分層驗證（Topic 存在性、健康度、節點屬性即時值、物理層驗證）
- ✅ RTAB-Map 純 2D Lidar SLAM 建圖，Loop closure 正常觸發，地圖累積完整（約 45m×58m 涵蓋整個倉庫場景）
- ✅ Localization 模式定位收斂穩定（covariance 恢復正常小數值）
- ✅ Nav2 costmap、planner、controller、bt_navigator 等全部 lifecycle node 成功啟動並保持 active
- ✅ 使用者於 Rviz2 下達 2D Goal Pose，AMR 全自動規劃路徑並抵達目標，`/cmd_vel` 由 Nav2 自主接管（非手動控制）

**Milestone 定義達成**：Perception → Localization → Navigation → Control 完整閉環驗證成功。

---

## 10. 已知限制與未來工作

| 項目 | 現況 |
|---|---|
| Isaac Sim 穩定性 | 存在因機器人資產重複 joint 命名疑似觸發的偶發 segfault，需進一步根治 |
| 邊建圖邊導航 | 可行但地圖會因 loop closure 持續變動，導致導航目標點座標失準，建議採用「探索一段、鞏固一段」的分段策略而非全程即時混合 |
| EKF 感測融合 | 已完成設計規劃，尚未實測驗證對定位穩定度的實際改善幅度 |
| 自然語言導航 | 尚待建立「地點名稱→座標」對照表，並串接 Nav2 action client 完成自然語言指令解析 |
| Sim-to-Real | 尚未進行，本專案僅完成模擬環境內驗證 |

---

## 11. 附錄：指令與參數速查表

### 環境設定
```bash
conda deactivate
source /opt/ros/humble/setup.bash
echo $ROS_DOMAIN_ID
```

### 完整啟動順序
```bash
# 1. 點雲降維
ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args \
  -r cloud_in:=/front_3d_lidar/lidar_points -r scan:=/scan_3d \
  -p use_sim_time:=true -p target_frame:=chassis_link \
  -p min_height:=0.3 -p max_height:=1.5 \
  -p angle_min:=-3.14159 -p angle_max:=3.14159 -p angle_increment:=0.01745 \
  -p range_min:=0.1 -p range_max:=50.0 -p use_inf:=true

# 2. RTAB-Map（定位模式）
ros2 launch rtabmap_launch rtabmap.launch.py \
    localization:=true \
    rtabmap_args:="--Grid/Sensor 0 --Grid/3D false --Grid/RangeMax 0" \
    depth:=false subscribe_rgb:=false \
    subscribe_scan:=true scan_topic:=/scan_3d subscribe_scan_cloud:=false \
    odom_topic:=/odom frame_id:=chassis_link approx_sync:=true \
    use_sim_time:=true rtabmap_viz:=true \
    visual_odometry:=false icp_odometry:=false map_topic:=/map

# 3. Nav2
ros2 launch nav2_bringup navigation_launch.py \
    use_sim_time:=true params_file:=/home/dododog/nav2_params_custom.yaml
```

### 常用驗證指令
```bash
ros2 topic info <topic> -v          # Publisher/Subscription count 是否 ≥1
ros2 topic hz <topic>                # 頻率健康度
ros2 topic echo <topic> --once       # 內容合理性
ros2 run tf2_ros tf2_echo <A> <B>    # TF 是否存在且合理
ros2 run tf2_tools view_frames        # 完整 TF 樹視覺化
ros2 node info <node>                 # 完整訂閱/發布清單
ros2 param get <node> <param>         # 確認實際生效參數值
```

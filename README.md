# AMR Autonomous Navigation — Isaac Sim × ROS2

在 Isaac Sim 中建立完整的自駕車（AMR）數位孿生系統：感知、SLAM 建圖定位、Nav2 自主導航的完整實作與除錯紀錄。

## 目標

驗證從感測器資料擷取、即時定位建圖（SLAM）、到自主導航規劃的完整技術鏈路，作為 Sim-to-Real 轉移的基礎驗證平台。

| 層次 | 內容 |
|---|---|
| 感知層 | Lidar、Camera、IMU 資料擷取與 ROS2 發布 |
| 定位建圖層 | 建立環境地圖，並在既有地圖中持續定位 |
| 導航層 | 依地圖與即時定位，規劃並執行路徑 |

## 環境

- Isaac Sim 4.5、ROS2 Humble、RTAB-Map、Nav2
- 機器人平台：Nova Carter（差速驅動）
- 測試場景：Simple_Warehouse

## 系統架構

```
Isaac Sim（感知層）
ROS2_clock → ROS2_lidar → ROS2_camera → ROS2_imu → ROS2_odom_tf → ROS2_control
            │ ROS2 topics（經 ROS2 Bridge）
            ▼
pointcloud_to_laserscan（3D → 2D 降維）
            ▼
RTAB-Map（SLAM 建圖／定位）：Mapping ←→ Localization
            │ /map (OccupancyGrid)
            ▼
Nav2（路徑規劃與控制）
            │ /cmd_vel
            ▼
Isaac Sim ROS2_control（驅動輪子）
```

**關鍵架構決策**：採純 2D Lidar SLAM，不依賴相機——RGB-D 融合涉及過多額外變因（Frame ID對齊、時間同步、渲染負載），純 Lidar 架構把品質變因收斂到單一參數（3D點雲降維的高度切片範圍），除錯效率顯著提升。

## 六張核心 Action Graph

| Graph | 目的 |
|---|---|
| ROS2_clock | 發布 /clock，統一時間基準 |
| ROS2_odom_tf | 發布 /odom 與動態/靜態 TF（最容易踩坑） |
| ROS2_lidar | 發布 PointCloud2 |
| ROS2_camera | 發布 RGB/Depth 影像 |
| ROS2_imu | 發布 IMU 訊息 |
| ROS2_control | cmd_vel → 輪子驅動 |

節點型別與接線細節見 `docs/action_graphs.md`

## 達成之里程碑

- ✅ 六張 Action Graph 皆通過分層驗證
- ✅ RTAB-Map 純 2D Lidar SLAM 建圖，Loop closure 正常觸發（約45m×58m 倉儲場景）
- ✅ Localization 模式定位收斂穩定
- ✅ Nav2 全部 lifecycle node 成功啟動並保持 active
- ✅ Rviz2 下達 2D Goal Pose，AMR 全自動規劃路徑並抵達目標

**Perception → Localization → Navigation → Control 完整閉環驗證成功。**

## 除錯歷程精選

| 現象 | 根本原因 |
|---|---|
| 車體被判定「定在原地」 | Compute Odometry 輸出未接到 Raw Transform Tree |
| /map 或 costmap Publisher count: 0 | RTAB-Map 與 Nav2 兩端 map_topic 參數不一致（**除錯耗時最久**） |
| 地圖顯示錯位、持續跳動 | 資料庫因多次中斷重啟混雜不連續 Map ID |
| Isaac Sim 無預警 Segfault | 機器人資產重複 joint 命名疑似觸發底層記憶體問題 |

完整 11 項除錯記錄見 `docs/debugging_log.md`

## 已知限制

- Isaac Sim 偶發 segfault 尚待根治
- 邊建圖邊導航會因 loop closure 導致目標座標失準
- EKF 感測融合已設計但尚未實測
- Sim-to-Real 尚未進行

## 資料夾結構

```
action_graphs/           — 六張 Action Graph 定義與腳本
launch/                    — RTAB-Map / Nav2 launch 檔案與參數
scripts/                     — 資產探索、座標轉換等工具腳本
docs/
  architecture.md
  action_graphs.md
  slam_setup.md
  nav2_setup.md
  debugging_log.md
  ekf_design.md
reports/                        — amr_digital_twin_technical_report.md 完整技術報告
```

## 相關專案

- [isaac-sim-agent](../isaac-sim-agent) — 本專案的六張 Action Graph 已封裝為 Agent 可呼叫的固定範本工具

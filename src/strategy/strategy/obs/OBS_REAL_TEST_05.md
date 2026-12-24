# 實機測試 OBS-05：修好頭部指令、IMU 對零點，重做 D／E 輪（2026-12-21）

**機器人：** 小人型（今天從另一台電腦控制；訓練機 192.168.1.53 連不到機器人，檔案用隨身碟搬）
**每個指令前面都標了在哪裡跑：**
- 【機器人 終端 1／2／3】= 機器人上的終端
- 【訓練機】= 192.168.1.53 這台
所有指令都可以整段複製，**不用改任何數字**。

## OBS-04 發生了什麼

| 問題 | 原因 | 修法 |
|---|---|---|
| 頭部指令沒動作 | `/Head_Topic` 有兩個訂閱者（馬達 driver、地圖節點）。`ros2 topic pub --once` 等到**第一個**連上就送出並結束，先連上的若是地圖節點，driver 就收不到 | 手打指令改成 `-r 5 -t 5`（1 秒內送 5 次）；腳本改成等兩個訂閱者都連上 |
| **急停可能也沒送到** | `/ContinousMode_Topic` 一樣有 walking 和地圖節點兩個訂閱者 | 急停改成 `-r 5 -t 5` |
| E-2 掃描沒跑 | `--pans '-30,0,30'`：argparse 把 `-30` 當成選項 | 改成 `--pans=-30,0,30` |
| D 輪 0.5 線都在 50、1.0 線在 120（預期 45、95） | 同樣站姿 201，IMU 今天讀 roll −2.0、pitch −16.9，12-18 標定時是 +1.6、−12.6。IMU 多讀 4.3° 前傾，算出來剛好是這個方向的誤差 | 地圖節點收到 `/obs_map/reset` 時（201 站好、步態關），把當下 IMU 對齊到標定讀值，之後只用差值 |

## 這次的檔案

| 檔案 | md5 前 8 碼 | 改了什麼 |
|---|---|---|
| obsmap_geom.py | `4a9763df` | 沒改（OBS-04 那版） |
| obsmap_node.py | `d919ed15` | reset 時 IMU 對零點；period_t 從 walking_node 讀 |
| obsmap_gait_test.py | `7e776137` | 等 walking 和地圖節點都連上才開始 |
| obsmap_head_scan.py | `e92763f6` | 等 driver 和地圖節點都連上才開始；印訂閱者數量 |
| obsmap_core.py | `9e10716a` | 沒改 |

**急停（新的，任何一個機器人終端貼）：**
```bash
ros2 topic pub -r 5 -t 5 /ContinousMode_Topic std_msgs/msg/Int16 "{data: 0}"
```

---

## 0. 搬檔

訓練機上已經打包好：`/home/iclab/obs_test05.tgz`（4 個 .py）。用隨身碟或平常的方式放到**機器人的家目錄**（`~/obs_test05.tgz`）。

### 0-1【機器人 終端 3】解開並對 md5
```bash
tar xzf ~/obs_test05.tgz -C ~/ros2_kid/src/strategy/strategy/obs && cd ~/ros2_kid/src/strategy/strategy/obs && md5sum obsmap_geom.py obsmap_node.py obsmap_gait_test.py obsmap_head_scan.py obsmap_core.py && cd ~
```
應該看到：`4a9763df…`、`d919ed15…`、`7e776137…`、`e92763f6…`、`9e10716a…`。**有一個不對就停。**

## 1. 開機

walking、driver、相機那些照常開著就好，**不要開策略**。

### 1-1【機器人 終端 1】地圖節點（舊的 Ctrl-C 關掉再貼，一定要重開）
```bash
source /opt/ros/humble/setup.bash && source ~/ros2_kid/install/setup.bash && mkdir -p ~/obs_bags ~/obs_logs && PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_node.py 2>&1 | tee ~/obs_logs/t05_node.txt
```
開頭要有 `neck_z=0.505 fx=271.3`，幾秒內出現 `period_t 依 walking_node 改成 280 ms`。

### 1-2【機器人 終端 2】和【機器人 終端 3】各貼一次
```bash
source /opt/ros/humble/setup.bash && source ~/ros2_kid/install/setup.bash && mkdir -p ~/obs_bags ~/obs_logs && cd ~/obs_bags
```

## 2. 第 D 輪：站著看距離線（5 分鐘）

**擺場地：** 捲尺從**腳尖**往正前方拉（0 cm 對腳尖）。

### D-1【機器人 終端 3】關步態 → 送步態參數 → 站姿 29 → 站姿 201
```bash
set -o pipefail; ros2 topic pub -r 5 -t 5 /ContinousMode_Topic std_msgs/msg/Int16 "{data: 0}" && sleep 2 && PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --only_gait 2>&1 | tee ~/obs_logs/t05_send_gait.txt && sleep 2 && ros2 topic pub --once /package/Sector std_msgs/msg/Int16 "{data: 29}" && sleep 2 && ros2 topic pub --once /package/Sector std_msgs/msg/Int16 "{data: 201}" && sleep 5 && echo "201 好了"
```
要看到 `步態參數一致` 和 `201 好了`。

### D-2【機器人 終端 3】IMU 對零點（201 站好、不要碰機器人）
```bash
ros2 topic pub --once /obs_map/reset std_msgs/msg/Bool "{data: true}"
```
終端 1 要出現 `IMU 基準：讀值 roll … pitch … → 對齊標定 (1.58, -12.6)，偏差 (…)`。**把這行抄下來**（或拍照）。

### D-3【機器人 終端 2】開始錄
```bash
ros2 bag record -o t05_static /camera1/image_raw /processed_image /joint_states /package/sensorpackage /obs_map/overlay /obs_map/grid /obs_map/pose 2>&1 | tee ~/obs_logs/t05_static_bag.txt
```

### D-4【機器人 終端 3】頭到 1450（這次頭應該自己會動）
```bash
ros2 topic pub -r 5 -t 5 /Head_Topic tku_msgs/msg/HeadPackage "{id: 1, position: 2048, speed: 60}" && ros2 topic pub -r 5 -t 5 /Head_Topic tku_msgs/msg/HeadPackage "{id: 2, position: 1450, speed: 60}"
```
→ 各條線落在捲尺（從腳尖）幾 cm。

### D-5【機器人 終端 3】頭到 1550
```bash
ros2 topic pub -r 5 -t 5 /Head_Topic tku_msgs/msg/HeadPackage "{id: 2, position: 1550, speed: 60}"
```

### D-6【機器人 終端 3】頭到 1650
```bash
ros2 topic pub -r 5 -t 5 /Head_Topic tku_msgs/msg/HeadPackage "{id: 2, position: 1650, speed: 60}"
```

**預期（從腳尖）：0.5 線 ≈ 45 cm、1.0 線 ≈ 95 cm（只有 1650 看得到）。**

| | 0.5 線 | 1.0 線 | 1.5 線 |
|---|---|---|---|
| tilt 1450 | | | |
| tilt 1550 | | | |
| tilt 1650 | | | |

D 輪錄影繼續開著，直接做 E 輪。

## 3. 第 E 輪：地圖上的牆（10 分鐘）

**擺場地：** 藍牆正對機器人、擺在正前方，牆前緣離腳尖 **80 cm**，牆中間對準捲尺。機器人不要動。

### E-1【機器人 終端 3】清空地圖（也會再對一次 IMU 零點）
```bash
ros2 topic pub --once /obs_map/reset std_msgs/msg/Bool "{data: true}"
```

### E-2【機器人 終端 3】站著掃一輪頭（約 30 秒）
```bash
set -o pipefail; PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_head_scan.py --pans=-30,0,30 --tilts=1650,1550,1450 --hold 2.0 2>&1 | tee ~/obs_logs/t05_scan.txt && ros2 topic pub --once /obs_map/end_scan std_msgs/msg/Bool "{data: true}"
```
開頭要印 `/Head_Topic 訂閱者 2 個`，然後頭會轉 9 個位置。掃完看俯視地圖：牆應該在前方約 0.85 m。**拍俯視地圖截圖。**

### E-3【機器人 終端 2】按 Ctrl-C 停錄

### E-4【機器人 終端 2】開始錄踏步
```bash
ros2 bag record -o t05_step /camera1/image_raw /processed_image /joint_states /package/sensorpackage /obs_map/overlay /obs_map/grid /obs_map/pose /ChangeContinuousValue_Topic /ContinousMode_Topic /walking_params 2>&1 | tee ~/obs_logs/t05_step_bag.txt
```

### E-5【機器人 終端 3】頭到 1550，原地踏步 8 秒
```bash
ros2 topic pub -r 5 -t 5 /Head_Topic tku_msgs/msg/HeadPackage "{id: 2, position: 1550, speed: 60}" && sleep 1 && PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -600 --y 150 --theta -1.5 --sec 8 --pre 1 --post 1 2>&1 | tee ~/obs_logs/t05_step.txt
```
開頭要印 `訂閱者：ContinousMode 2 個、ContinuousValue 2 個` 和 `步態參數一致`。
踏步時看 overlay：藍牆前緣相對距離線跳動的範圍。停好後不要搬，量：左腳尖、右腳尖各往前幾 cm、偏左右幾 cm。

### E-6【機器人 終端 2】按 Ctrl-C 停錄

| | 結果 |
|---|---|
| D-2 IMU 基準那一行 | |
| E-2 俯視地圖上牆的距離（目測） | ___ m |
| E-5 踏步時牆前緣在 overlay 跳動範圍 | ___ 到 ___ |
| E-5 停下後腳的位置 | 左 ___ 右 ___ 偏 ___ |

## 4. 收尾

把機器人上的這些資料用隨身碟搬到訓練機的 `/home/iclab/obs_real_test05/`：
- `~/obs_bags/t05_static`、`~/obs_bags/t05_step`（整個資料夾）
- `~/obs_bags/t04_static`、`~/obs_bags/t04_step`（OBS-04 的，有的話）
- `~/obs_logs`（整個資料夾）

表格、IMU 基準那行、俯視地圖截圖給 Claude。

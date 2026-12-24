# 實機測試 OBS-04：驗證新的相機參數與步態週期（2026-12-19）

**機器人：** 小人型 `iclab@192.168.1.58`
**每個指令前面都標了在哪裡跑：**
- 【訓練機】= 這台桌機（不是 ssh 進機器人）
- 【機器人 終端 1／2／3】= 先 `ssh iclab@192.168.1.58` 進機器人，在那個終端直接貼
所有指令都可以整段複製，**不用改任何數字**。

## 為什麼要測

用 OBS-02／03 的資料算出新參數，這次上機確認：

| 項目 | 舊 | 新 | 來源 |
|---|---|---|---|
| 焦距 fx／fy | 219／219 | 271／270（+24%），有鏡頭畸變 | t02_checker 155 張 |
| 頭 tilt 偏差 | 0° | −5.5° | OBS-02 B 輪 6 個點 |
| tilt 軸高度 neck_z | 0.48 m | 0.505 m | 同上，加上平視鏡頭離地 52 cm |
| 距離原點 | 沒定義 | 兩腳踝軸中點（腳尖往後 5 cm） | OBS-03 B-2 |
| 步態週期 period_t | 寫死 300 ms | 從 walking_node 讀（現在 280） | OBS-03 C 輪推算 |

用新參數重算 OBS-02 B 輪，6 個點誤差都在 3 cm 內。這次要看：**① 站著時距離線準不準 ② 原地踏步時地圖上的牆會不會跑掉。**

## 這次改了什麼

| 檔案 | md5 前 8 碼 | 改了什麼 |
|---|---|---|
| obsmap_geom.py | `4a9763df` | 新內參、畸變、外參；overlay 距離線也加上畸變 |
| obsmap_node.py | `73c80050` | period_t 從 `/walking_params` 讀 |
| obsmap_gait_test.py | `bdf9a2e8` | 沒改（OBS-03 傳過了） |
| obsmap_core.py | `9e10716a` | 沒改 |
| obsmap_head_scan.py | `648d4ce9` | 沒改 |

**急停：** 一個人一直扶著機器人。腳本卡住時，在任何一個機器人終端貼：
```bash
ros2 topic pub --once /ContinousMode_Topic std_msgs/msg/Int16 "{data: 0}"
```

**要準備：** 捲尺、紙膠帶、一面藍牆。

---

## 0. 傳檔

### 0-1【訓練機】傳兩個改過的檔，並對 md5
```bash
cd $HOME/ros2_kid/src/strategy/strategy/obs && scp obsmap_geom.py obsmap_node.py iclab@192.168.1.58:~/ros2_kid/src/strategy/strategy/obs/ 2>&1 | tee $HOME/obs_scp_test04.txt; ssh iclab@192.168.1.58 'cd ~/ros2_kid/src/strategy/strategy/obs && md5sum obsmap_geom.py obsmap_node.py obsmap_gait_test.py obsmap_core.py obsmap_head_scan.py' 2>&1 | tee -a $HOME/obs_scp_test04.txt
```
應該看到：`4a9763df…`、`73c80050…`、`bdf9a2e8…`、`9e10716a…`、`648d4ce9…`。**有一個不對就停，跟 Claude 說。**

## 1. 開機

照平常的方式開：相機、image、馬達 driver、walking、IMU、web_video_server。**不要開策略。**

### 1-1【機器人 終端 1】地圖節點（舊的還開著的話先 Ctrl-C 關掉，一定要重開才會載入新參數）
```bash
source /opt/ros/humble/setup.bash && source ~/ros2_kid/install/setup.bash && mkdir -p ~/obs_bags ~/obs_logs && PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_node.py 2>&1 | tee ~/obs_logs/t04_node.txt
```
開頭要看到 `neck_z=0.505 fx=271.3`，接著一行 `period_t 依 walking_node 改成 280 ms`（walking 沒開的話這行不會出現，開了之後幾秒內會出現）。
瀏覽器開兩個分頁：
- 相機＋距離線：`http://192.168.1.58:8080/stream?topic=/obs_map/overlay`
- 俯視地圖：`http://192.168.1.58:8080/stream?topic=/obs_map/image`

### 1-2【機器人 終端 2】和【機器人 終端 3】各貼一次
```bash
source /opt/ros/humble/setup.bash && source ~/ros2_kid/install/setup.bash && mkdir -p ~/obs_bags ~/obs_logs && cd ~/obs_bags
```

## 2. 第 D 輪：站著看距離線（5 分鐘）

**擺場地：** 跟上次一樣，捲尺從**腳尖**往正前方拉（0 cm 對腳尖）。

### D-1【機器人 終端 3】關步態 → 送步態參數 → 站姿 29 → 站姿 201
```bash
set -o pipefail; ros2 topic pub --once /ContinousMode_Topic std_msgs/msg/Int16 "{data: 0}" && sleep 2 && PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --only_gait 2>&1 | tee ~/obs_logs/t04_send_gait.txt && sleep 2 && ros2 topic pub --once /package/Sector std_msgs/msg/Int16 "{data: 29}" && sleep 2 && ros2 topic pub --once /package/Sector std_msgs/msg/Int16 "{data: 201}" && sleep 5 && echo "201 好了"
```
要看到 `步態參數一致` 和 `201 好了`。

### D-2【機器人 終端 2】開始錄
```bash
ros2 bag record -o t04_static /camera1/image_raw /processed_image /joint_states /package/sensorpackage /obs_map/overlay /obs_map/grid /obs_map/pose 2>&1 | tee ~/obs_logs/t04_static_bag.txt
```

### D-3【機器人 終端 3】頭到 1450
```bash
ros2 topic pub --once /Head_Topic tku_msgs/msg/HeadPackage "{id: 1, position: 2048, speed: 60}" && ros2 topic pub --once /Head_Topic tku_msgs/msg/HeadPackage "{id: 2, position: 1450, speed: 60}"
```
→ 各條線落在捲尺（從腳尖量）幾 cm。

### D-4【機器人 終端 3】頭到 1550
```bash
ros2 topic pub --once /Head_Topic tku_msgs/msg/HeadPackage "{id: 2, position: 1550, speed: 60}"
```
→ 同上。

### D-5【機器人 終端 3】頭到 1650
```bash
ros2 topic pub --once /Head_Topic tku_msgs/msg/HeadPackage "{id: 2, position: 1650, speed: 60}"
```
→ 同上。

**如果新參數是對的，從腳尖量應該是：0.5 線 ≈ 45 cm、1.0 線 ≈ 95 cm、1.5 線 ≈ 145 cm**（距離線現在是從腳踝軸算，腳尖在它前面 5 cm）。
差 5 cm 以內就算對。另外 tilt 1450 應該只看得到 0.5 線。

**D 輪表格（從腳尖量的捲尺讀數）：**

| | 0.5 線 | 1.0 線 | 1.5 線 | 2.0 線 |
|---|---|---|---|---|
| tilt 1450 | | | | |
| tilt 1550 | | | | |
| tilt 1650 | | | | |

D 輪錄影繼續開著，直接做 E 輪。

## 3. 第 E 輪：地圖上的牆準不準（10 分鐘）

**擺場地：** 藍牆**正對機器人、擺在正前方**，牆的前緣（靠機器人那一面）離腳尖 **80 cm**，牆的中間對準捲尺。機器人不要動。

### E-1【機器人 終端 3】清空地圖
```bash
ros2 topic pub --once /obs_map/reset std_msgs/msg/Bool "{data: true}"
```

### E-2【機器人 終端 3】站著掃一輪頭（約 30 秒）
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_head_scan.py --pans '-30,0,30' --tilts '1650,1550,1450' --hold 2.0 2>&1 | tee ~/obs_logs/t04_scan.txt && ros2 topic pub --once /obs_map/end_scan std_msgs/msg/Bool "{data: true}"
```
掃完看俯視地圖，牆應該出現在機器人前方約 0.85 m（地圖從腳踝軸算）。**拍一張俯視地圖的截圖。**

### E-3【機器人 終端 2】按 Ctrl-C 停錄 D、E 輪

### E-4【機器人 終端 2】開始錄踏步
```bash
ros2 bag record -o t04_step /camera1/image_raw /processed_image /joint_states /package/sensorpackage /obs_map/overlay /obs_map/grid /obs_map/pose /ChangeContinuousValue_Topic /ContinousMode_Topic /walking_params 2>&1 | tee ~/obs_logs/t04_step_bag.txt
```

### E-5【機器人 終端 3】頭到 1550，原地踏步 8 秒
```bash
ros2 topic pub --once /Head_Topic tku_msgs/msg/HeadPackage "{id: 2, position: 1550, speed: 60}" && sleep 2 && PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -600 --y 150 --theta -1.5 --sec 8 --pre 1 --post 1 2>&1 | tee ~/obs_logs/t04_step.txt
```
踏步時看 overlay：藍牆的前緣應該一直在 0.5 和 1.0 線中間偏 1.0 那邊，**看它有沒有跟著步伐上下跳很多**（記一下大概跳幾 cm 的範圍）。
停好後**不要搬它**，跟上次一樣量：左腳尖、右腳尖各往前幾 cm，偏左右幾 cm。

### E-6【機器人 終端 2】按 Ctrl-C 停錄

**E 輪表格：**

| | 結果 |
|---|---|
| E-2 俯視地圖上牆的距離（目測） | ___ m |
| E-5 踏步時牆前緣在 overlay 上跳動的範圍 | 大約 ___ cm 到 ___ cm |
| E-5 停下後腳的位置 | 左 ___ 右 ___ 偏 ___ |

## 4. 收尾

### 4-1【訓練機】把資料拉回來
```bash
mkdir -p $HOME/obs_real_test04 && rsync -av iclab@192.168.1.58:~/obs_bags/t04_static iclab@192.168.1.58:~/obs_bags/t04_step iclab@192.168.1.58:~/obs_logs $HOME/obs_real_test04/ 2>&1 | tee $HOME/obs_real_test04_rsync.txt
```
表格和俯視地圖截圖給 Claude。

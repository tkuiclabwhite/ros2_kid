# 實機測試 OBS-06：調好原地踏步、踏步中掃描標定

**機器人：** 小人型 `iclab@192.168.1.58`
**每個指令前面都標了在哪裡跑：**
- 【訓練機】= 192.168.1.53 這台（機器人要連在這台的網路上）
- 【機器人 終端 1／2／3／4】= 機器人上的終端（這次要開 4 個）

所有指令都可以整段複製，**不用改任何數字**。

## 為什麼要測

1. 機器人上的 obs.py（12-10 版）stay 是 **(−400, −100, 0)**。OBS-01～05 誤用了舊版的 (−600, 150, −1.5)，原地踏步每秒右轉 5°。這次先確認新值踏起來穩不穩，不穩就當場調。
2. 比賽中不會停下來，所以地圖改成**原地踏步時也能掃描**：每個頭部角度看 3 秒、多幀平均，等開始移動或收到 end_scan 才寫進地圖。這次要用已知距離的牆，比較「站著掃」和「踏步中掃」各準不準。

## 這次的檔案

| 檔案 | md5 前 8 碼 | 改了什麼（跟 OBS-05 比） |
|---|---|---|
| obsmap_geom.py | `0c8e7d42` | 相機參數換成兩天折衷的值 |
| obsmap_core.py | `bee709c4` | 原地踏步時也收掃描畫面（每 2 幀收 1 幀）；走路時不寫地圖 |
| obsmap_node.py | `e4ed9e8c` | stay 值直接讀 obs.py；IMU 先低通濾波再用 |
| obsmap_gait_test.py | `1dacd0bc` | stay 值直接讀 obs.py；新增 `--stay_only` |
| obsmap_head_scan.py | `e92763f6` | 沒改（OBS-05 那版） |

**stay 值只認 obs.py 開頭的 `STAY_X`／`STAY_Y`／`STAY_THETA`。** 當場調 stay 就照平常的方式改 obs.py，文件裡的指令都不用動。
地圖節點只在**啟動時**讀 obs.py，所以改完 obs.py 之後要重開地圖節點（1-1）。

**急停**（任何一個機器人終端都能貼）：
```bash
ros2 topic pub -r 5 -t 5 /ContinousMode_Topic std_msgs/msg/Int16 "{data: 0}"
```

**要準備：** 捲尺、紙膠帶、一面藍牆。

---

## 0. 傳檔（A、B 選一種）

### 0-1A【訓練機】機器人連在這台的網路上時，用這個
```bash
cd $HOME/ros2_kid/src/strategy/strategy/obs && scp obsmap_geom.py obsmap_core.py obsmap_node.py obsmap_gait_test.py obsmap_head_scan.py iclab@192.168.1.58:~/ros2_kid/src/strategy/strategy/obs/ 2>&1 | tee $HOME/obs_scp_test06.txt; ssh iclab@192.168.1.58 'cd ~/ros2_kid/src/strategy/strategy/obs && md5sum obsmap_geom.py obsmap_core.py obsmap_node.py obsmap_gait_test.py obsmap_head_scan.py && grep -n "^STAY_" obs.py' 2>&1 | tee -a $HOME/obs_scp_test06.txt
```

### 0-1B【機器人 終端 1】連不到、要用隨身碟時，用這個
先把訓練機上的 `/home/iclab/obs_test06.tgz` 放到機器人的家目錄（`~/obs_test06.tgz`），再貼：
```bash
tar xzf ~/obs_test06.tgz -C ~/ros2_kid/src/strategy/strategy/obs && cd ~/ros2_kid/src/strategy/strategy/obs && md5sum obsmap_geom.py obsmap_core.py obsmap_node.py obsmap_gait_test.py obsmap_head_scan.py && grep -n "^STAY_" obs.py && cd ~
```

兩種方法都要看到：`0c8e7d42…`、`bee709c4…`、`e4ed9e8c…`、`1dacd0bc…`、`e92763f6…`，還有 `STAY_X = -400`、`STAY_Y = -100`、`STAY_THETA = 0`。**有一個不對就停。**

## 1. 開機

照平常的方式開：相機、image、馬達 driver、walking、IMU、web_video_server。**不要開策略。**

### 1-1【機器人 終端 1】地圖節點（舊的開著就 Ctrl-C 關掉再貼）
```bash
source /opt/ros/humble/setup.bash && source ~/ros2_kid/install/setup.bash && mkdir -p ~/obs_bags ~/obs_logs && PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_node.py 2>&1 | tee -a ~/obs_logs/t06_node.txt
```
開頭要看到 `neck_z=0.51 fx=271.3 odom_kx=1.0 stay=(-400, -100, 0)`。
瀏覽器開兩個分頁：
- 相機：`http://192.168.1.58:8080/stream?topic=/obs_map/overlay`
- 俯視地圖：`http://192.168.1.58:8080/stream?topic=/obs_map/image`

### 1-2【機器人 終端 2】【終端 3】【終端 4】各貼一次
```bash
source /opt/ros/humble/setup.bash && source ~/ros2_kid/install/setup.bash && mkdir -p ~/obs_bags ~/obs_logs && cd ~/obs_bags
```

## 2. 第 S 輪：原地踏步穩不穩（10 分鐘，不穩就當場調）

**擺場地：** 地上貼十字，機器人兩腳腳尖對準橫線、正中間對準直線。

### S-1【機器人 終端 3】關步態 → 送步態參數 → 站姿 29 → 站姿 201
```bash
set -o pipefail; ros2 topic pub -r 5 -t 5 /ContinousMode_Topic std_msgs/msg/Int16 "{data: 0}" && sleep 2 && PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --only_gait 2>&1 | tee -a ~/obs_logs/t06_send_gait.txt && sleep 2 && ros2 topic pub --once /package/Sector std_msgs/msg/Int16 "{data: 29}" && sleep 2 && ros2 topic pub --once /package/Sector std_msgs/msg/Int16 "{data: 201}" && sleep 5 && echo "201 好了"
```
要看到 `步態參數一致` 和 `201 好了`。終端 1 會出現 `period_t 依 walking_node 改成 280 ms`。

### S-2【機器人 終端 2】開始錄
```bash
ros2 bag record -o t06_stay /processed_image /joint_states /package/sensorpackage /ChangeContinuousValue_Topic /ContinousMode_Topic 2>&1 | tee ~/obs_logs/t06_stay_bag.txt
```

### S-3【機器人 終端 3】用 obs.py 的 stay 原地踏 20 秒
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --stay_only --sec 20 --pre 1 --post 1 2>&1 | tee -a ~/obs_logs/t06_stay.txt
```
開頭要看到 `原地踏步值 (-400, -100, 0)  來源：…/obs.py`。
停好後量：左腳尖、右腳尖各往前幾 cm、整體偏左右幾 cm。轉了幾度看最後一行 `RESULT` 的「走的那段 Δyaw」。

**合格標準：轉 10° 以內、移動 5 cm 以內。**
- **合格** → 直接到 S-4。
- **不合格** → 照你們平常的方式改 obs.py 的 `STAY_X／STAY_Y／STAY_THETA`，把機器人搬回十字，**再貼一次 S-3**（同一個指令，腳本每次都會重新讀 obs.py）。調到合格為止，每一次的數字都記進下面的表。
  調好後：終端 1 按 Ctrl-C，重貼 1-1，讓地圖節點讀到新的 stay（開頭的 `stay=(…)` 要是新值）。

### S-4【機器人 終端 2】按 Ctrl-C 停錄

**S 輪表格：**

| 次 | STAY_X, Y, THETA | 左腳尖 cm | 右腳尖 cm | 偏左右 cm | Δyaw |
|---|---|---|---|---|---|
| 1 | −400, −100, 0 | | | | |
| 2 | | | | | |
| 3 | | | | | |

## 3. 第 W 輪：牆在 60 cm（10 分鐘）

**擺場地：** 捲尺從**腳尖**往正前方拉（0 cm 對腳尖）。藍牆正對機器人，牆前緣離腳尖 **60 cm**，牆的中間對準捲尺。機器人站姿 201、步態關著（姿勢跑掉就重貼 S-1）。

### W-1【機器人 終端 2】開始錄
```bash
ros2 bag record -o t06_w60 /camera1/image_raw /processed_image /joint_states /package/sensorpackage /obs_map/overlay /obs_map/grid /obs_map/pose /ChangeContinuousValue_Topic /ContinousMode_Topic 2>&1 | tee ~/obs_logs/t06_w60_bag.txt
```

### W-2【機器人 終端 3】清空地圖 + IMU 對零點（不要碰機器人）
```bash
ros2 topic pub --once /obs_map/reset std_msgs/msg/Bool "{data: true}"
```
終端 1 要出現 `IMU 基準：…`。

### W-3【機器人 終端 4】站著掃（約 15 秒）
```bash
set -o pipefail; PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_head_scan.py --pans=0 --tilts=1650,1550,1450 --hold 3.0 2>&1 | tee -a ~/obs_logs/t06_w60_scan_static.txt && ros2 topic pub --once /obs_map/end_scan std_msgs/msg/Bool "{data: true}"
```
掃完**拍俯視地圖截圖**（站著掃）。牆應該在前方約 0.65 m（地圖從腳踝軸算，腳尖在它前面 5 cm）。

### W-4【機器人 終端 3】再清空一次地圖（也會再對一次零點）
```bash
ros2 topic pub --once /obs_map/reset std_msgs/msg/Bool "{data: true}"
```

### W-5【機器人 終端 3】原地踏步 30 秒
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --stay_only --sec 30 --pre 1 --post 1 2>&1 | tee -a ~/obs_logs/t06_w60_step.txt
```

### W-6【機器人 終端 4】W-5 開始後**馬上**貼：等 4 秒，踏步中掃（約 15 秒）
```bash
sleep 4 && set -o pipefail; PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_head_scan.py --pans=0 --tilts=1650,1550,1450 --hold 3.0 2>&1 | tee -a ~/obs_logs/t06_w60_scan_step.txt && ros2 topic pub --once /obs_map/end_scan std_msgs/msg/Bool "{data: true}"
```
掃完（印出 `掃描結束`）**拍俯視地圖截圖**（踏步中掃）。終端 3 的步態會自己在 30 秒時停下。
停好後**不要搬它**，量：左腳尖、右腳尖各往前幾 cm、偏左右幾 cm。

### W-7【機器人 終端 2】按 Ctrl-C 停錄

## 4. 第 W 輪：牆在 100 cm（10 分鐘）

**擺場地：** 機器人搬回十字（腳尖對 0 cm）。藍牆前緣離腳尖 **100 cm**，牆中間對準捲尺。姿勢跑掉就重貼 S-1。

### W-8【機器人 終端 2】開始錄
```bash
ros2 bag record -o t06_w100 /camera1/image_raw /processed_image /joint_states /package/sensorpackage /obs_map/overlay /obs_map/grid /obs_map/pose /ChangeContinuousValue_Topic /ContinousMode_Topic 2>&1 | tee ~/obs_logs/t06_w100_bag.txt
```

### W-9【機器人 終端 3】清空地圖 + IMU 對零點
```bash
ros2 topic pub --once /obs_map/reset std_msgs/msg/Bool "{data: true}"
```

### W-10【機器人 終端 4】站著掃
```bash
set -o pipefail; PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_head_scan.py --pans=0 --tilts=1650,1550,1450 --hold 3.0 2>&1 | tee -a ~/obs_logs/t06_w100_scan_static.txt && ros2 topic pub --once /obs_map/end_scan std_msgs/msg/Bool "{data: true}"
```
拍俯視地圖截圖。牆應該在約 1.05 m（tilt 1450 看不到這麼遠，是正常的）。

### W-11【機器人 終端 3】再清空一次
```bash
ros2 topic pub --once /obs_map/reset std_msgs/msg/Bool "{data: true}"
```

### W-12【機器人 終端 3】原地踏步 30 秒
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --stay_only --sec 30 --pre 1 --post 1 2>&1 | tee -a ~/obs_logs/t06_w100_step.txt
```

### W-13【機器人 終端 4】W-12 開始後馬上貼
```bash
sleep 4 && set -o pipefail; PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_head_scan.py --pans=0 --tilts=1650,1550,1450 --hold 3.0 2>&1 | tee -a ~/obs_logs/t06_w100_scan_step.txt && ros2 topic pub --once /obs_map/end_scan std_msgs/msg/Bool "{data: true}"
```
拍俯視地圖截圖。步態停好後量腳的位置。

### W-14【機器人 終端 2】按 Ctrl-C 停錄

**W 輪表格：**

| | 牆前緣離腳尖 | 站著掃：地圖上牆距（目測） | 踏步掃：地圖上牆距（目測） | 踏步後腳：左／右／偏 cm |
|---|---|---|---|---|
| W 60 | 60 cm | ___ m | ___ m | |
| W 100 | 100 cm | ___ m | ___ m | |

## 5. 收尾

### 5-1A【訓練機】機器人連在這台的網路上時
```bash
mkdir -p $HOME/obs_real_test06 && rsync -av iclab@192.168.1.58:~/obs_bags/t06_stay iclab@192.168.1.58:~/obs_bags/t06_w60 iclab@192.168.1.58:~/obs_bags/t06_w100 iclab@192.168.1.58:~/obs_logs $HOME/obs_real_test06/ 2>&1 | tee $HOME/obs_real_test06_rsync.txt
```

### 5-1B 連不到時
用隨身碟把機器人上的 `~/obs_bags/t06_stay`、`~/obs_bags/t06_w60`、`~/obs_bags/t06_w100`、`~/obs_logs` 搬到訓練機的 `/home/iclab/obs_real_test06/`。

把表格和截圖給 Claude；如果有改 stay，也要附上最後用的 STAY 值。

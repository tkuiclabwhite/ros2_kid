# 實機測試 OBS-01：避障地圖第一次上機採樣（2026-12-18 寫）

**機器人：** 小人型 `iclab@192.168.1.58`（這次用 .58）。
**目的：** 只錄資料，不讓新程式控制機器人。所有參數都帶回訓練機離線擬合。
**要部署的新檔：** 只新增到 `~/ros2_kid/src/strategy/strategy/obs/`，**不 build、不改任何既有檔**。

| 檔案 | md5（前 8 碼） | 做什麼 |
|---|---|---|
| obsmap_geom.py | `629930cd` | 相機投影 |
| obsmap_core.py | `9e10716a` | 地圖 |
| obsmap_node.py | `3825783e` | ROS 節點，只訂閱、只發 /obs_map/*，不送任何控制 |
| obsmap_gait_test.py | `0ae37052` | 第 3 輪：固定步長走固定秒數 |
| obsmap_head_scan.py | `648d4ce9` | 第 2 輪：頭照網格轉一輪 |

（obs.py 本機 md5 `08e7b5b2`，第 1 步順便對一下機器人上的版本，第 4 輪會用到。）

**這次第一次上機的東西：** 上面 5 個檔全部。

**電池：** 開始前、第 3 輪前、結束時各記一次電壓（V）。步態距離會跟電壓有關。

**要先準備：**
- 棋盤格：`obsmap_checker_8x6_25mm.pdf` 用 A4、**100%／實際大小**印，貼在硬紙板上，**用尺量 8 格總長**（應該是 200 mm）
- 捲尺、紙膠帶、麥克筆
- 2～3 面藍牆、紅門、黃洞（1 個）

**這次看：**
1. 相機看到的距離準不準：`/obs_map/overlay` 畫的 0.5／1.0／1.5 m 線，有沒有落在地上貼的膠帶上。
   現在的參數是猜的（頭高 0.48 m、內參用 640 那組除以 2），**預期會差好幾公分到十幾公分**，差多少正是這次要量的。
2. 頭部刻度、IMU 的正負號跟程式假設的一不一樣（程式假設：pan 刻度 > 2048 往左、tilt < 2048 往下、IMU yaw 左轉變大）。
3. 步態每次差多少：同一個指令走 3 次，距離差幾 %。模擬用的是 ±15%。
4. obs 的站姿下鏡頭實際離地多高（模擬用 0.48 m 頸部 + 約 3 cm）。

**急停：** 一個人隨時扶著機器人。步態測試中按 Ctrl-C 會先送原地踏步再關步態。
腳本卡住時，在任何一個機器人終端打：
```bash
ros2 topic pub --once /ContinousMode_Topic std_msgs/msg/Int16 "{data: 0}"
```

---

### 0. 本機先算 md5（訓練機）
```bash
cd $HOME/ros2_kid/src/strategy/strategy/obs && md5sum obsmap_geom.py obsmap_core.py obsmap_node.py obsmap_gait_test.py obsmap_head_scan.py obs.py 2>&1 | tee $HOME/obs_md5_local_test01.txt
```
前 8 碼要跟上面的表一樣。

### 1. 唯讀檢查機器人（訓練機）
```bash
ssh iclab@192.168.1.58 'cd ~/ros2_kid/src/strategy/strategy/obs && ls -l && md5sum obs.py ddd.py && ls obsmap_* 2>&1; df -h ~ | tail -1' 2>&1 | tee $HOME/obs_check_58_test01.txt
```
應該是：`ls obsmap_*` 出現 **No such file**（機器人上還沒有），硬碟剩 **> 5 GB**。
obs.py 不是 `08e7b5b2` 也沒關係（機器人上的可能比較新），記下來就好。
**如果已經有 obsmap_ 開頭的檔，先停，跟 Claude 說。**

### 2. 傳檔（訓練機）
```bash
cd $HOME/ros2_kid/src/strategy/strategy/obs && scp obsmap_geom.py obsmap_core.py obsmap_node.py obsmap_gait_test.py obsmap_head_scan.py iclab@192.168.1.58:~/ros2_kid/src/strategy/strategy/obs/ 2>&1 | tee $HOME/obs_scp_test01.txt; ssh iclab@192.168.1.58 'cd ~/ros2_kid/src/strategy/strategy/obs && md5sum obsmap_geom.py obsmap_core.py obsmap_node.py obsmap_gait_test.py obsmap_head_scan.py' 2>&1 | tee -a $HOME/obs_scp_test01.txt
```
最後 5 行的 md5 要跟第 0 步一樣。

### 3. 開機（機器人）
照平常的方式開：相機、image（色模要先調好藍／紅／黃）、馬達 driver、walking、IMU、web_video_server（8080）。**不要開策略。**

以下每個「機器人」終端都是 **ssh 進機器人後直接打**，開頭先 source：
```bash
source /opt/ros/humble/setup.bash && source ~/ros2_kid/install/setup.bash && mkdir -p ~/obs_bags ~/obs_logs
```

檢查 topic 有沒有、幾 Hz（機器人）：
```bash
{ for t in /camera1/image_raw /processed_image /joint_states /package/sensorpackage; do echo "== $t"; timeout 6 ros2 topic hz $t | tail -2; done; } 2>&1 | tee ~/obs_logs/t3_hz.txt
```
應該是：image_raw、processed_image 約 30 Hz（至少 > 10），joint_states、sensorpackage 都有數字。**有一個沒有就停。**

開地圖節點（機器人，終端 M，整場一直開著）：
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_node.py 2>&1 | tee ~/obs_logs/node.txt
```
瀏覽器開兩個畫面：
`http://192.168.1.58:8080/stream?topic=/obs_map/overlay`（相機畫面加距離線）、
`http://192.168.1.58:8080/stream?topic=/obs_map/image`（俯視地圖）。

### 4. 第 0 輪：正負號（10 分鐘）

機器人站好（sector 29）。終端 E 看數字（機器人）：
```bash
ros2 topic echo /joint_states 2>&1 | grep -A30 "^name" | head -80 | tee ~/obs_logs/r0_joint_names.txt
```
（看一次 name 的順序裡 22、23 在第幾個，Ctrl-C。）

頭往 pan +30°（機器人）：
```bash
ros2 topic pub --once /Head_Topic tku_msgs/msg/HeadPackage "{id: 1, position: 2389, speed: 60}"
```
→ **記下頭是往機器人自己的左邊還是右邊轉。**（程式假設：左。）

頭低下去（機器人）：
```bash
ros2 topic pub --once /Head_Topic tku_msgs/msg/HeadPackage "{id: 2, position: 1450, speed: 60}"
```
→ 應該是低頭（程式假設 < 2048 = 往下）。再把 pan 轉回來：
```bash
ros2 topic pub --once /Head_Topic tku_msgs/msg/HeadPackage "{id: 1, position: 2048, speed: 60}"
```

IMU 正負號（機器人，終端 E）：
```bash
ros2 topic echo /package/sensorpackage 2>&1 | grep -E "^(yaw|pitch|roll):" | tee ~/obs_logs/r0_imu.txt
```
一個人把機器人**整隻抱起來**：（1）往前低頭約 20°、（2）左邊往下倒約 20°、（3）原地往左轉約 45°，每個動作停 3 秒再回正。
→ **記下三個動作時 pitch／roll／yaw 是變大還是變小。**

頭網格會轉到 pan ±60°，順便在這裡確認不會扯到線（機器人）：
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_head_scan.py --hold 0.5 2>&1 | tee ~/obs_logs/r0_headscan_try.txt
```
扯到線就把後面所有的 `--pans` 改小，例如 `--pans -45,-20,0,20,45`。

### 5. 第 1 輪：相機內參（10 分鐘）

錄影（機器人，終端 B）：
```bash
cd ~/obs_bags && ros2 bag record -o r1_checker /camera1/image_raw /joint_states 2>&1 | tee ~/obs_logs/r1_bag.txt
```
棋盤格拿在相機前 **30～100 cm**，慢慢移動約 **90 秒**：整張畫面四個角落都要經過，再傾斜各個方向。不要太快（會糊）。
Ctrl-C 停錄。**記下量到的 8 格總長（mm）。**
（2026-12-18 印好的那張：外框長邊 9 格 222 mm、短邊 7 格 176 mm → 每格 24.67 × 25.14 mm，印表機兩個方向縮放差約 2%，離線標定用長寬分開的格子大小。）

### 6. 第 2 輪：相機外參與站姿（30 分鐘）——最重要

**擺場地：** 在地上貼一條膠帶當「正前方」軸線，原點打一個十字。
沿軸線在 **0.5／1.0／1.5／2.0 m** 貼橫的膠帶（地圖節點畫的距離線要對齊這些）。
擺三面藍牆（都量「**面向機器人那一側的下緣**」）：
- 牆 A：正前方，跟軸線垂直，下緣中點在 x = 0.60 m、y = 0
- 牆 B：x = 1.20 m、中心 y = +0.45 m（左），跟軸線垂直
- 牆 C：跟軸線平行，在右邊 y = −0.50 m，從 x = 0.5 到牆尾
- 黃洞：中心大約 x = 1.7 m、y = −0.2 m
- 紅門：x 大約 2.3 m，正對軸線

**實際擺好後全部重量一次，寫在下面的表**（擺不到剛好沒關係，寫實際值）。有邊界線就量兩條線的 y。

| 物件 | 量到的位置（m） |
|---|---|
| 牆 A 下緣兩端 | |
| 牆 B 下緣兩端 | |
| 牆 C 靠機器人那側兩端 | |
| 黃洞四角 | |
| 紅門：紅板下緣離地高、兩端 | |
| 邊界線 y（左／右） | |

**機器人站姿 a（obs 停下來掃描時的姿勢）：**
機器人放在原點附近面向前方，先讓它踏步再停，這就是 obs 掃描時的姿勢（機器人）：
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -600 --sec 0.1 --pre 3 --post 1 2>&1 | tee ~/obs_logs/r2a_stance.txt
```
停好之後**不要再碰它**，量：
- 兩個腳踝中點的 (x, y)，和兩個腳尖的 (x, y)（算朝向）
- 鏡頭中心離地高度：頭在 tilt 2048（平視）時量一次

錄（機器人，終端 B）：
```bash
cd ~/obs_bags && ros2 bag record -o r2a_static /camera1/image_raw /processed_image /joint_states /package/sensorpackage /Head_Topic /obs_map/overlay 2>&1 | tee ~/obs_logs/r2a_bag.txt
```
頭轉一輪（機器人，終端 H）：
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_head_scan.py 2>&1 | tee ~/obs_logs/r2a_headscan.txt
```
**一邊看 overlay：** 1.0 m 的線落在 1.0 m 膠帶的前面還是後面、差多少，寫下來（tilt 1450 那排最清楚）。
掃描結束後終端 B Ctrl-C。

**機器人站姿 b（sector 29 直接站，不踏步）：** 機器人送回 sector 29 站好，同樣量腳的位置和鏡頭高度，錄 `-o r2b_static`、再跑一次 head_scan（log 改成 `r2b_`）。

**站姿 c（原地踏步時頭的晃動）：** 頭固定在 pan 2048、tilt 1550。錄 `-o r2c_step`（同上 topic），然後：
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -600 --sec 20 --pre 1 --post 1 2>&1 | tee ~/obs_logs/r2c_step.txt
```

### 7. 第 3 輪：步態（30 分鐘）

先記電池電壓。錄（機器人，終端 B，整輪一個檔）：
```bash
cd ~/obs_bags && ros2 bag record -o r3_gait /processed_image /joint_states /package/sensorpackage /Head_Topic /ChangeContinuousValue_Topic /ContinousMode_Topic 2>&1 | tee ~/obs_logs/r3_bag.txt
```
每一趟：在地上標出起點時兩個腳踝中點（貼膠帶），跑腳本，停好後量**終點腳踝中點的前後、左右距離**和朝向，寫進表格。
數值跟 obs.py 一樣（MAX_FORWARD 2500/200、SMALL_FORWARD 1500/200、STAY −600/150/−1.5、平移 −500/−900、−450/900）。

| # | 指令（機器人） | 前後 cm | 左右 cm | IMU Δyaw | 備註 |
|---|---|---|---|---|---|
| 1～3 | `--x 2500 --y 200 --sec 10` | | | | |
| 4～6 | `--x 1500 --y 200 --sec 10` | | | | |
| 7 | `--x -600 --y 150 --sec 30`（原地踏步） | | | | |
| 8～9 | `--x -500 --y -900 --sec 6`（右平移） | | | | |
| 10～11 | `--x -450 --y 900 --sec 6`（左平移） | | | | |

完整指令（機器人，終端 G；`N` 換成第幾趟）：
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x 2500 --y 200 --sec 10 2>&1 | tee ~/obs_logs/r3_N.txt
```
（換成表格裡那一行的參數。）最後一行 `RESULT` 會印 IMU Δyaw。

### 8. 第 4 輪：用舊策略走完整場（30 分鐘）

場地照比賽擺（牆、紅門、黃洞隨便換位置）。每一趟：

錄（機器人，終端 B）：
```bash
cd ~/obs_bags && ros2 bag record -o r4_run_N /camera1/image_raw /processed_image /joint_states /package/sensorpackage /Head_Topic /ChangeContinuousValue_Topic /ContinousMode_Topic /Zoom_In_Topic /package/Sector /obs_map/image 2>&1 | tee ~/obs_logs/r4_bag_N.txt
```
地圖歸零（機器人，機器人在起點時送）：
```bash
ros2 topic pub --once /obs_map/reset std_msgs/msg/Bool "{data: true}"
```
然後照平常方式啟動 obs 策略。看 `/obs_map/image`：牆有沒有出現在對的位置、走一段之後有沒有重影。
走完／撞到／出界都 Ctrl-C 停錄，**拍一張場地照片（從起點後方拍）**，記下結果。做 3～5 趟。

### 9. 收尾：把資料拉回訓練機（訓練機）
```bash
mkdir -p $HOME/obs_real_test01 && rsync -av iclab@192.168.1.58:~/obs_bags iclab@192.168.1.58:~/obs_logs $HOME/obs_real_test01/ 2>&1 | tee $HOME/obs_real_test01/rsync.txt
```
照片和上面的表格也放進 `$HOME/obs_real_test01/`，跟 Claude 說「拉好了」。

## 結果（之後填）

| 項目 | 模擬／目前假設 | 實機 |
|---|---|---|
| pan 刻度 > 2048 | 往左 | |
| tilt 刻度 < 2048 | 往下 | |
| IMU 往前低頭 pitch | ? | |
| IMU 左轉 yaw | 變大 | |
| 鏡頭離地（站姿 a / b） | 約 0.51 m | |
| 1.0 m 線偏差（tilt 1450） | 0 | |
| 內參 fx（320×240） | 219（640 那組 ÷ 2） | |
| 前進 2500×10 s 三次 | 每次差 ±15% | |
| 原地踏步 30 s 漂移 | 0 | |

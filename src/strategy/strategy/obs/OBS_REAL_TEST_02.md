# 實機測試 OBS-02：重錄棋盤格、obs 站姿（201）的相機距離、步態（2026-12-18）

**機器人：** 小人型 `iclab@192.168.1.58`
**每個指令前面都標了在哪裡跑：**
- 【訓練機】= 這台桌機（不是 ssh 進機器人）
- 【機器人 終端 1／2／3】= 先 `ssh iclab@192.168.1.58` 進機器人，在那個終端直接貼
所有指令都可以整段複製，**不用改任何數字**。

## 這次測什麼

| 輪 | 內容 | 為什麼 |
|---|---|---|
| A | 重錄棋盤格 | 第一次的資料算不出焦距（板子斜得不夠） |
| B | obs 站姿 201：相機畫的 0.5／1.0／1.5／2.0 m 線實際落在幾 cm | 上次是站姿 29，而且 IMU pitch 正負號反了，這次改好了再量 |
| C | 步態 12 趟 | 上次直接跳到 2500 會跌，腳本改成跟 obs.py 一樣從 1500 慢慢加 |

## 這次改了什麼（跟 OBS-01 比）

| 檔案 | md5 前 8 碼 | 改了什麼 |
|---|---|---|
| obsmap_geom.py | `1d585013` | IMU pitch 正負號反過來（實測往前低頭 pitch 是負的） |
| obsmap_gait_test.py | `447bea60` | 往前走照 obs.py 從 1500 每 0.3 秒加 200；預設 theta 改 −0.5 |
| obsmap_core.py | `9e10716a` | 沒改 |
| obsmap_node.py | `3825783e` | 沒改 |
| obsmap_head_scan.py | `648d4ce9` | 沒改 |

**急停：** 一個人一直扶著機器人。步態腳本按 Ctrl-C 會先原地踏步再關步態。腳本卡住時，在任何一個機器人終端貼：
```bash
ros2 topic pub --once /ContinousMode_Topic std_msgs/msg/Int16 "{data: 0}"
```

**要準備：** 棋盤格（貼在硬板上）、捲尺、紙膠帶。電池電壓開始和結束各記一次。

---

## 0. 傳檔

### 0-1【訓練機】傳兩個改過的檔，並對 md5
```bash
cd $HOME/ros2_kid/src/strategy/strategy/obs && scp obsmap_geom.py obsmap_gait_test.py iclab@192.168.1.58:~/ros2_kid/src/strategy/strategy/obs/ 2>&1 | tee $HOME/obs_scp_test02.txt; ssh iclab@192.168.1.58 'cd ~/ros2_kid/src/strategy/strategy/obs && md5sum obsmap_geom.py obsmap_gait_test.py obsmap_core.py obsmap_node.py obsmap_head_scan.py' 2>&1 | tee -a $HOME/obs_scp_test02.txt
```
應該看到：`1d585013…`、`447bea60…`、`9e10716a…`、`3825783e…`、`648d4ce9…`。**有一個不對就停，跟 Claude 說。**

## 1. 開機

照平常的方式開：相機、image、馬達 driver、walking、IMU、web_video_server。**不要開策略。**

### 1-1【機器人 終端 1】地圖節點（上次的節點還開著的話先 Ctrl-C 關掉，因為要載入新的 geom）
```bash
source /opt/ros/humble/setup.bash && source ~/ros2_kid/install/setup.bash && mkdir -p ~/obs_bags ~/obs_logs && PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_node.py 2>&1 | tee ~/obs_logs/t02_node.txt
```
瀏覽器開：`http://192.168.1.58:8080/stream?topic=/obs_map/overlay`

### 1-2【機器人 終端 2】和【機器人 終端 3】各貼一次
```bash
source /opt/ros/humble/setup.bash && source ~/ros2_kid/install/setup.bash && cd ~/obs_bags
```

## 2. 第 A 輪：棋盤格（5 分鐘）

### A-1【機器人 終端 2】開始錄
```bash
ros2 bag record -o t02_checker /camera1/image_raw /joint_states 2>&1 | tee ~/obs_logs/t02_checker_bag.txt
```
拿法：
1. **每個姿勢停 1 秒再換**，不要一直晃
2. 一半的時間把板子**斜 45° 左右**：往左傾、往右傾、往上傾、往下傾各好幾次
3. **近**：板子佔畫面一半左右（約 25～35 cm）；**遠**：80～100 cm，也要有
4. 四個角落和正中間都要經過
5. 總共約 2 分鐘

### A-2【機器人 終端 2】按 Ctrl-C 停錄

## 3. 第 B 輪：obs 站姿 201，相機距離線（20 分鐘）

**擺場地：** 機器人站的位置貼十字。從**兩個腳踝的中點**正前方拉捲尺貼在地上（0 cm 對腳踝中點），拉到 2.5 m。

### B-1【機器人 終端 3】關步態 → 站姿 29 → 等 2 秒 → 站姿 201（一個指令做完，約 8 秒）
```bash
ros2 topic pub --once /ContinousMode_Topic std_msgs/msg/Int16 "{data: 0}" && sleep 2 && ros2 topic pub --once /package/Sector std_msgs/msg/Int16 "{data: 29}" && sleep 2 && ros2 topic pub --once /package/Sector std_msgs/msg/Int16 "{data: 201}" && sleep 5 && echo "201 好了"
```
等印出「201 好了」。確認機器人的腳踝中點在捲尺 0 cm、面向捲尺方向（不對就把機器人整隻搬正）。

### B-2【機器人 終端 2】開始錄
```bash
ros2 bag record -o t02_201 /camera1/image_raw /processed_image /joint_states /package/sensorpackage /obs_map/overlay 2>&1 | tee ~/obs_logs/t02_201_bag.txt
```

### B-3【機器人 終端 3】頭平視（量鏡頭高度用）
```bash
ros2 topic pub --once /Head_Topic tku_msgs/msg/HeadPackage "{id: 1, position: 2048, speed: 60}" && ros2 topic pub --once /Head_Topic tku_msgs/msg/HeadPackage "{id: 2, position: 2048, speed: 60}"
```
→ 量**鏡頭中心離地幾 cm**，寫進下面的表。

### B-4【機器人 終端 3】頭低到 1450（obs 用的高度）
```bash
ros2 topic pub --once /Head_Topic tku_msgs/msg/HeadPackage "{id: 2, position: 1450, speed: 60}"
```
→ 看 overlay：0.5／1.0／1.5／2.0 m 四條線，各落在捲尺的幾 cm（看不到就寫「沒有」）。

### B-5【機器人 終端 3】頭到 1550
```bash
ros2 topic pub --once /Head_Topic tku_msgs/msg/HeadPackage "{id: 2, position: 1550, speed: 60}"
```
→ 同上，四條線各在幾 cm。

### B-6【機器人 終端 3】頭到 1650
```bash
ros2 topic pub --once /Head_Topic tku_msgs/msg/HeadPackage "{id: 2, position: 1650, speed: 60}"
```
→ 同上。

### B-7【機器人 終端 3】原地踏步 3 秒再停（obs 走一段停下來的姿勢）
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -600 --y 150 --theta -1.5 --sec 0.1 --pre 3 --post 1 2>&1 | tee ~/obs_logs/t02_201_step.txt
```
停好後**不要搬它**，量它現在腳踝中點在捲尺的幾 cm、偏左右幾 cm。

### B-8【機器人 終端 3】頭回 1450
```bash
ros2 topic pub --once /Head_Topic tku_msgs/msg/HeadPackage "{id: 2, position: 1450, speed: 60}"
```
→ 四條線各在捲尺的幾 cm（捲尺讀數直接寫，我會扣掉腳的位置）。再把頭平視量一次鏡頭高度：
```bash
ros2 topic pub --once /Head_Topic tku_msgs/msg/HeadPackage "{id: 2, position: 2048, speed: 60}"
```

### B-9【機器人 終端 2】按 Ctrl-C 停錄

**第 B 輪表格：**

| | 鏡頭離地 cm | 0.5 線 | 1.0 線 | 1.5 線 | 2.0 線 |
|---|---|---|---|---|---|
| 201，tilt 1450 | （B-3 量） | | | | |
| 201，tilt 1550 | | | | | |
| 201，tilt 1650 | | | | | |
| 踏步後，tilt 1450 | （B-8 量） | | | | |
| 踏步後腳踝中點位置 | 捲尺 ___ cm、偏 左／右 ___ cm | | | | |

## 4. 第 C 輪：步態（30 分鐘）

### C-0【機器人 終端 2】開始錄（12 趟錄在同一個檔）
```bash
ros2 bag record -o t02_gait /processed_image /joint_states /package/sensorpackage /ChangeContinuousValue_Topic /ContinousMode_Topic 2>&1 | tee ~/obs_logs/t02_gait_bag.txt
```

每一趟：**機器人在站姿 201、步態關著**，腳踝中點對準地上的起點膠帶 → 貼指令 → 停好後量終點腳踝中點**往前幾 cm、往左或往右幾 cm** → 寫進表 → 把機器人搬回起點。
每一趟開始前，如果機器人姿勢跑掉，先重貼一次 B-1。

### C-1【機器人 終端 3】前進最快（obs 的 max_speed），第 1 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x 2500 --y 200 --theta -0.5 --sec 10 2>&1 | tee ~/obs_logs/t02_gait_01.txt
```
開頭會印 `x = 1500`、`1700`…，代表在慢慢加速。

### C-2【機器人 終端 3】前進最快，第 2 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x 2500 --y 200 --theta -0.5 --sec 10 2>&1 | tee ~/obs_logs/t02_gait_02.txt
```

### C-3【機器人 終端 3】前進最快，第 3 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x 2500 --y 200 --theta -0.5 --sec 10 2>&1 | tee ~/obs_logs/t02_gait_03.txt
```

### C-4【機器人 終端 3】前進小步（obs 的 small_forward），第 1 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x 1500 --y 200 --theta -0.5 --sec 10 2>&1 | tee ~/obs_logs/t02_gait_04.txt
```

### C-5【機器人 終端 3】前進小步，第 2 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x 1500 --y 200 --theta -0.5 --sec 10 2>&1 | tee ~/obs_logs/t02_gait_05.txt
```

### C-6【機器人 終端 3】前進小步，第 3 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x 1500 --y 200 --theta -0.5 --sec 10 2>&1 | tee ~/obs_logs/t02_gait_06.txt
```

### C-7【機器人 終端 3】原地踏步 20 秒（obs 的 stay）
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -600 --y 150 --theta -1.5 --sec 20 2>&1 | tee ~/obs_logs/t02_gait_07.txt
```
上次這個轉了 −41.5°，這次看還是不是。

### C-8【機器人 終端 3】往右平移（obs 的 slope_right_translate），第 1 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -500 --y -900 --theta -2 --sec 6 2>&1 | tee ~/obs_logs/t02_gait_08.txt
```

### C-9【機器人 終端 3】往右平移，第 2 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -500 --y -900 --theta -2 --sec 6 2>&1 | tee ~/obs_logs/t02_gait_09.txt
```

### C-10【機器人 終端 3】往左平移（obs 的 slope_left_translate），第 1 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -450 --y 900 --theta 0 --sec 6 2>&1 | tee ~/obs_logs/t02_gait_10.txt
```

### C-11【機器人 終端 3】往左平移，第 2 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -450 --y 900 --theta 0 --sec 6 2>&1 | tee ~/obs_logs/t02_gait_11.txt
```

### C-12【機器人 終端 3】原地右轉（obs 的 preturn_right），5 秒
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -600 --y 350 --theta -4 --sec 5 2>&1 | tee ~/obs_logs/t02_gait_12.txt
```

### C-13【機器人 終端 2】按 Ctrl-C 停錄

**第 C 輪表格**（Δyaw 抄 log 最後 `RESULT` 那行的「走的那段 Δyaw」）：

| 趟 | 指令 | 往前 cm | 往左(+)／右(−) cm | Δyaw | 有沒有跌／晃 |
|---|---|---|---|---|---|
| 1 | 2500 前進 10 s | | | | |
| 2 | 2500 前進 10 s | | | | |
| 3 | 2500 前進 10 s | | | | |
| 4 | 1500 前進 10 s | | | | |
| 5 | 1500 前進 10 s | | | | |
| 6 | 1500 前進 10 s | | | | |
| 7 | 原地踏步 20 s | | | | |
| 8 | 右平移 6 s | | | | |
| 9 | 右平移 6 s | | | | |
| 10 | 左平移 6 s | | | | |
| 11 | 左平移 6 s | | | | |
| 12 | 原地右轉 5 s | | | | |

## 5. 收尾

### 5-1【訓練機】把這次的資料拉回來
```bash
mkdir -p $HOME/obs_real_test02 && rsync -av iclab@192.168.1.58:~/obs_bags/t02_checker iclab@192.168.1.58:~/obs_bags/t02_201 iclab@192.168.1.58:~/obs_bags/t02_gait iclab@192.168.1.58:~/obs_logs $HOME/obs_real_test02/ 2>&1 | tee $HOME/obs_real_test02_rsync.txt
```
表格拍照或打字給 Claude。

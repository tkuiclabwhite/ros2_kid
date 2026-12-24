# 實機測試 OBS-03：補測 OBS-02 從 B-7 開始的部分，這次有送步態參數（2026-12-18）

**機器人：** 小人型 `iclab@192.168.1.58`
**每個指令前面都標了在哪裡跑：**
- 【訓練機】= 這台桌機（不是 ssh 進機器人）
- 【機器人 終端 1／2／3】= 先 `ssh iclab@192.168.1.58` 進機器人，在那個終端直接貼
所有指令都可以整段複製，**不用改任何數字**。

## 為什麼有這一份

OBS-02 做到 B-7 就停了。原因是我的步態腳本沒有送步態參數，walking_node 就用 Parameter.py 的預設值走
（period_t 360、lift_height 2.5），跟 obs 平常用的不一樣。

這次的做法跟 Walking 網頁按 **Send Gait** 一樣：讀 `obs/Parameter/WalkingParameter.ini`，
組成 JSON 發到 `/walking_params_update`。目前機器人上這個檔的值是：

| period_t | t_dsp | lift_height | com_y_swing | COM_HEIGHT（網頁固定送） | COM_Y_shift（網頁固定送） |
|---|---|---|---|---|---|
| 280 | 0 | 3.0 | 0 | 29.5 | 0 |

**注意：** 網頁的 Send Gait 也會帶 COM_HEIGHT，walking_node 收到後會重算一次站姿，機器人會動一下。
所以順序固定是：**先送參數，再做 29 → 201**（B-1）。之後每一趟走之前，腳本只會「問」walking_node
目前的值跟 ini 對不對，**不會重送**；如果不對，腳本會印 `!! 步態參數不對，不走`，這時重貼一次 B-1。

## 這次測什麼

| 輪 | 內容 | 時間 |
|---|---|---|
| B | 原地踏步 3 秒停下後，0.5／1.0／1.5／2.0 m 線各在捲尺幾 cm；量腳尖到腳踝中點的距離 | 10 分 |
| C | 步態 12 趟（跟 OBS-02 一樣） | 30 分 |

## 這次改了什麼

| 檔案 | md5 前 8 碼 | 改了什麼 |
|---|---|---|
| obsmap_gait_test.py | `bdf9a2e8` | 加 `--only_gait`（送步態參數）；走之前先比對參數，不對就不走 |
| obsmap_geom.py | `1d585013` | 沒改（OBS-02 傳過了） |
| obsmap_core.py | `9e10716a` | 沒改 |
| obsmap_node.py | `3825783e` | 沒改 |

**急停：** 一個人一直扶著機器人。步態腳本按 Ctrl-C 會先原地踏步再關步態。腳本卡住時，在任何一個機器人終端貼：
```bash
ros2 topic pub --once /ContinousMode_Topic std_msgs/msg/Int16 "{data: 0}"
```

---

## 0. 傳檔

### 0-1【訓練機】傳步態腳本，並對 md5
```bash
cd $HOME/ros2_kid/src/strategy/strategy/obs && scp obsmap_gait_test.py iclab@192.168.1.58:~/ros2_kid/src/strategy/strategy/obs/ 2>&1 | tee $HOME/obs_scp_test03.txt; ssh iclab@192.168.1.58 'cd ~/ros2_kid/src/strategy/strategy/obs && md5sum obsmap_gait_test.py obsmap_geom.py obsmap_core.py obsmap_node.py && cat Parameter/WalkingParameter.ini' 2>&1 | tee -a $HOME/obs_scp_test03.txt
```
應該看到：`bdf9a2e8…`、`1d585013…`、`9e10716a…`、`3825783e…`，下面印出的 ini 是 `period_t=280`、`lift_height=3.0`。**有一個不對就停，跟 Claude 說。**

## 1. 開機

如果 OBS-02 的東西都還開著（相機、image、driver、walking、IMU、web_video_server、地圖節點），**不用重開**，直接跳到 1-2。
全部重開的話，策略**不要開**，地圖節點照 1-1 開。

### 1-1【機器人 終端 1】地圖節點（還開著就跳過）
```bash
source /opt/ros/humble/setup.bash && source ~/ros2_kid/install/setup.bash && mkdir -p ~/obs_bags ~/obs_logs && PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_node.py 2>&1 | tee ~/obs_logs/t03_node.txt
```
瀏覽器開：`http://192.168.1.58:8080/stream?topic=/obs_map/overlay`

### 1-2【機器人 終端 2】和【機器人 終端 3】各貼一次（已經 source 過的終端也再貼一次沒關係）
```bash
source /opt/ros/humble/setup.bash && source ~/ros2_kid/install/setup.bash && mkdir -p ~/obs_bags ~/obs_logs && cd ~/obs_bags
```

## 2. 第 B 輪：踏步後的相機距離（10 分鐘）

**擺場地：** 跟 OBS-02 一樣，捲尺從**腳踝中點**正前方拉出去（0 cm 對腳踝中點）。

### B-1【機器人 終端 3】關步態 → 送步態參數 → 站姿 29 → 站姿 201（一個指令做完，約 12 秒）
```bash
set -o pipefail; ros2 topic pub --once /ContinousMode_Topic std_msgs/msg/Int16 "{data: 0}" && sleep 2 && PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --only_gait 2>&1 | tee ~/obs_logs/t03_send_gait.txt && sleep 2 && ros2 topic pub --once /package/Sector std_msgs/msg/Int16 "{data: 29}" && sleep 2 && ros2 topic pub --once /package/Sector std_msgs/msg/Int16 "{data: 201}" && sleep 5 && echo "201 好了"
```
要看到兩行：`步態參數一致：{...'period_t': 280.0...}` 和 `201 好了`。
如果印 `!!` 開頭的字，後面的 29／201 不會做，把那行給 Claude。

### B-2【機器人 終端 3】量腳尖
不用貼指令。量：**腳尖（最前端）到兩個腳踝中點，往前幾 cm**。寫進表。
（OBS-02 的 B 輪你是從腳尖量的，我要用這個數字換算回腳踝中點。）

### B-3【機器人 終端 2】開始錄
```bash
ros2 bag record -o t03_step /camera1/image_raw /processed_image /joint_states /package/sensorpackage /obs_map/overlay 2>&1 | tee ~/obs_logs/t03_step_bag.txt
```

### B-4【機器人 終端 3】頭到 1450
```bash
ros2 topic pub --once /Head_Topic tku_msgs/msg/HeadPackage "{id: 1, position: 2048, speed: 60}" && ros2 topic pub --once /Head_Topic tku_msgs/msg/HeadPackage "{id: 2, position: 1450, speed: 60}"
```
→ 先記一次：四條線各在捲尺幾 cm（看不到寫「沒有」）。這是「還沒踏步」。

### B-5【機器人 終端 3】原地踏步 3 秒再停
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -600 --y 150 --theta -1.5 --sec 0.1 --pre 3 --post 1 2>&1 | tee ~/obs_logs/t03_step.txt
```
開頭要看到 `步態參數一致`。停好後**不要搬它**：
1. 量它現在的腳踝中點在捲尺幾 cm、偏左或偏右幾 cm。
2. 看 overlay，四條線各在捲尺幾 cm（捲尺讀數直接寫，我會扣掉腳的位置）。

### B-6【機器人 終端 2】按 Ctrl-C 停錄

**第 B 輪表格（捲尺讀數，0 cm = 一開始的腳踝中點）：**

| | 0.5 線 | 1.0 線 | 1.5 線 | 2.0 線 |
|---|---|---|---|---|
| 201，tilt 1450，還沒踏步（B-4） | | | | |
| 踏步後，tilt 1450（B-5） | | | | |

| 腳尖到腳踝中點 | 踏步後腳踝中點位置 |
|---|---|
| ___ cm | 捲尺 ___ cm、偏 左／右 ___ cm |

## 3. 第 C 輪：步態（30 分鐘）

### C-0【機器人 終端 2】開始錄（12 趟錄在同一個檔）
```bash
ros2 bag record -o t03_gait /processed_image /joint_states /package/sensorpackage /ChangeContinuousValue_Topic /ContinousMode_Topic /walking_params 2>&1 | tee ~/obs_logs/t03_gait_bag.txt
```

每一趟：**機器人在站姿 201、步態關著**，腳踝中點對準地上的起點膠帶 → 貼指令 → 停好後量終點腳踝中點**往前幾 cm、往左或往右幾 cm** → 寫進表 → 把機器人搬回起點。
- 每一趟開頭要印 `步態參數一致`，印 `!! 步態參數不對，不走` 就先重貼 B-1 再貼這一趟。
- 機器人姿勢跑掉也是重貼 B-1。

### C-1【機器人 終端 3】前進最快（obs 的 max_speed），第 1 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x 2500 --y 200 --theta -0.5 --sec 10 2>&1 | tee ~/obs_logs/t03_gait_01.txt
```
開頭會印 `x = 1500`、`1700`…，代表在慢慢加速。

### C-2【機器人 終端 3】前進最快，第 2 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x 2500 --y 200 --theta -0.5 --sec 10 2>&1 | tee ~/obs_logs/t03_gait_02.txt
```

### C-3【機器人 終端 3】前進最快，第 3 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x 2500 --y 200 --theta -0.5 --sec 10 2>&1 | tee ~/obs_logs/t03_gait_03.txt
```

### C-4【機器人 終端 3】前進小步（obs 的 small_forward），第 1 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x 1500 --y 200 --theta -0.5 --sec 10 2>&1 | tee ~/obs_logs/t03_gait_04.txt
```

### C-5【機器人 終端 3】前進小步，第 2 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x 1500 --y 200 --theta -0.5 --sec 10 2>&1 | tee ~/obs_logs/t03_gait_05.txt
```

### C-6【機器人 終端 3】前進小步，第 3 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x 1500 --y 200 --theta -0.5 --sec 10 2>&1 | tee ~/obs_logs/t03_gait_06.txt
```

### C-7【機器人 終端 3】原地踏步 20 秒（obs 的 stay）
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -600 --y 150 --theta -1.5 --sec 20 2>&1 | tee ~/obs_logs/t03_gait_07.txt
```
OBS-01 用預設參數轉了 −41.5°，這次看用 obs 參數還會不會。

### C-8【機器人 終端 3】往右平移（obs 的 slope_right_translate），第 1 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -500 --y -900 --theta -2 --sec 6 2>&1 | tee ~/obs_logs/t03_gait_08.txt
```

### C-9【機器人 終端 3】往右平移，第 2 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -500 --y -900 --theta -2 --sec 6 2>&1 | tee ~/obs_logs/t03_gait_09.txt
```

### C-10【機器人 終端 3】往左平移（obs 的 slope_left_translate），第 1 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -450 --y 900 --theta 0 --sec 6 2>&1 | tee ~/obs_logs/t03_gait_10.txt
```

### C-11【機器人 終端 3】往左平移，第 2 次
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -450 --y 900 --theta 0 --sec 6 2>&1 | tee ~/obs_logs/t03_gait_11.txt
```

### C-12【機器人 終端 3】原地右轉（obs 的 preturn_right），5 秒
```bash
PYTHONUNBUFFERED=1 python3 ~/ros2_kid/src/strategy/strategy/obs/obsmap_gait_test.py --x -600 --y 350 --theta -4 --sec 5 2>&1 | tee ~/obs_logs/t03_gait_12.txt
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

## 4. 收尾

### 4-1【訓練機】把 OBS-02 和 OBS-03 的資料一起拉回來
```bash
mkdir -p $HOME/obs_real_test03 && rsync -av iclab@192.168.1.58:~/obs_bags/t02_checker iclab@192.168.1.58:~/obs_bags/t02_201 iclab@192.168.1.58:~/obs_bags/t03_step iclab@192.168.1.58:~/obs_bags/t03_gait iclab@192.168.1.58:~/obs_logs $HOME/obs_real_test03/ 2>&1 | tee $HOME/obs_real_test03_rsync.txt
```
表格拍照或打字給 Claude。

---

## OBS-02 已經量到的（B-3～B-6，從**腳尖**量）

| 201 | 0.5 線 | 1.0 線 | 1.5 線 | 2.0 線 |
|---|---|---|---|---|
| 頭平視，鏡頭離地 | 52 cm | | | |
| tilt 1450 | 48 | 看不到 | 看不到 | 看不到 |
| tilt 1550 | 50 | 103.5（勉強） | 看不到 | 看不到 |
| tilt 1650 | 51 | 109 | 155（勉強） | 看不到 |

假設三列依序是 1450／1550／1650（OBS-02 文件的順序）。
跟 OBS-01（站姿 29、pitch 正負號還沒改：0.5／1.0／1.5 → 36／57／70 cm）比，已經接近很多；
剩下的偏差要等 B-2 的腳尖距離換算回腳踝中點，再拿 t02_201 bag 擬合。

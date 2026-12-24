# rl_driver（v6.x 實機部署）

> **12/14 更新（v6.10）**
> - 模型 `models/v6_10_model_35485.onnx`（yaml `rl_policy.model`）；站姿跟 v6.4 一樣（48 維、onnx 標記 v6.4）
> - 速度指令範圍：yaml `cmd_range: "auto"` 會從 onnx 記的訓練資料夾名稱分出 v6.6 以後的範圍
>   （vx 0.01~0.30、vy 0.01~0.10、wz 0.01~0.30；`kid_policy_core.CMD_SPEC`），v6.4 / v6.5 照舊 0.10~0.25
> - yaml：`hip_pitch_forward_deg` 0.0、`imu_trim_deg` [0, 0]（跟機器人上 12/10 的設定一樣）、`leg_zero_ticks` 全部 2048（.58；.59 之後也校正成 2048）
> - 啟動時終端機會印「速度指令範圍 v6.10（訓練資料夾名稱）：…」，確認是 v6.10 再上地面
>
> **12/14 指令上限 + 參數存檔**
> - 指令上限：**只能改 `config/rl_driver.yaml` 的 `cmd_limit`**（網頁不能改，避免第一次用的人不了解系統就改），改完重開 `rl_policy`
>   - 預設 `[0.0, 0.0, 0.0]` = 訓練最大值（0.3 / 0.1 / 0.3）；設得比訓練大 = 實機試超出範圍的指令；最多 0.5 / 0.3 / 0.8（`controller.CMD_HARD_LIMIT`）
> - 網頁 RL Control 的 Parameter 只有 `lift_height` → Send → `/rl/params`（std_msgs/String，JSON）
>   → `rl_policy` 套用、終端機印出全部參數、存到 `~/rl_logs/rl_runtime_params.yaml`；下次啟動讀回（yaml `load_runtime_params`）
> - `rl_policy` 每秒發 `/rl/params_state`（目前生效的參數 JSON）：網頁用它填抬腳高度，Velocity 的輸入範圍跟著 yaml 的上限走

以機器人上原本的 `rl_driver` 為基礎，加上策略節點和檢查工具。
**12/10 做法 A**：`rl_driver_node.py` 改成全身版（ID 1~23），介面和 `motor_control/driver_node` 相同（網頁、motion、walking、頭都能用），
另外多一組 `/rl/*` 給策略控制腿。腿平常是 lab 模式，`/rl/enable true` 後交給 RL；網頁按扭力（碰到腿）= 人接手，腿交回 lab。
PC 上的原稿在 `~/IsaacLab/deploy/rl_driver/`（多一個 PC 用的離線測試 `test_offline/`）。

三支節點：

| 節點 | 檔案 | 做什麼 |
|---|---|---|
| `rl_driver`（rl_policy.launch 裡叫 `dynamixel_driver`） | `rl_driver_node.py` | 全身 driver：原本 driver 的全部 topic + RL 腿部模式（50 Hz 先讀後寫、弧度介面、安全夾限，見檔頭） |
| `rl_policy` | `policy_node.py` | 收到 `/rl/joint_states` → 取最新 IMU → 策略推論 → 發 `/rl/joint_command` |
| `rl_check` | `check_node.py` | 只訂閱、不發布：關節資料頻率 / 抖動、IMU 實際頻率 / 座標 / 四元數慣例 |

觀測、動作、步態時鐘、指令模式全部用 `kid_policy_core.py`，跟 MuJoCo sim2sim 是同一份程式。

## 安裝（直接放在機器人的 `~/ros2_kid/src/rl_driver`）

舊版的 `rl_driver_node.py`、`setup.py`、`setup.cfg`、`package.xml` 備份在 `~/ros2_kid/backup_rl_driver_20261209/`
（有 COLCON_IGNORE，不會被 build；還原方法寫在那裡的 README.md）。

```bash
cd ~/ros2_kid
colcon build --symlink-install --packages-select rl_driver
source install/setup.bash
python3 -c "import onnxruntime, dynamixel_sdk; print('ok')"     # 確認 Python 套件都在
```

⚠️ 序列埠同時只能一支程式用：`rl_policy.launch.py` 已經包含完整系統（相機、walking、motion、網頁），
**不要再同時開 `usb_cam camera.launch.py`**。

## 上機測試

### 測試 1：通訊 + IMU（只讀，扭力關，機器人吊著或放在架上）
```bash
ros2 launch rl_driver rl_check.launch.py      # 終端機 1：IMU + rl_driver（看 [loop] 統計）
ros2 run rl_driver rl_check                   # 終端機 2：檢查畫面
```
詳細步驟和要記錄的數字見下一節的表格。

### 測試 2：空中跑策略（吊著、腳離地）
```bash
ros2 launch rl_driver rl_policy.launch.py      # 完整系統 + RL（取代 camera.launch.py）
ros2 topic echo /rl/status
ros2 topic pub --once /rl/enable std_msgs/msg/Bool "{data: true}"       # 3 秒移到站姿
ros2 topic pub --once /rl/go     std_msgs/msg/Bool "{data: true}"       # 跑策略（站立模式）
ros2 topic pub -r 10 /rl/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"   # 空中踏步；Ctrl+C → 自動回站立模式
ros2 topic pub --once /rl/go     std_msgs/msg/Bool "{data: false}"      # 回站姿
ros2 topic pub --once /rl/enable std_msgs/msg/Bool "{data: false}"      # ⚠️ 關扭力（扶好）
```

### 測試 3：著地（吊繩保護）
空中 enable → 站姿時放到地上 → 看 `/rl/status` 的傾斜 → go → 站立穩了再給 0.1 m/s。

每次 enable 會在 `~/rl_logs/` 存一個 csv（每圈的時間、觀測、動作、目標），測完傳回 PC。

## 離線測試（PC，用 MuJoCo 當假硬體）
```bash
cd ~/IsaacLab/deploy/rl_driver      # PC 上
~/bam/.venv/bin/python test_offline/sim_hw_test.py                    # IMU 20 Hz、指令延遲 10 ms
~/bam/.venv/bin/python test_offline/sim_hw_test.py --delay_ms 30      # 模擬「下一圈才寫」的延遲
```

# Baseline / 纯 δp / 因子图 三类实验命令

日期：2026-12-14  
工程：`/home/whysad/实验数据处理/nav_ekf_dis-main/20260323nav_kf`

本文只整理三类对比实验的启动命令：

1. **Baseline**：原始 range 更新，无 δp；
2. **纯 δp EKF**：固定 δp 标定，EKF 自身计算 LOS，不启动因子图；
3. **δp EKF + 因子图滑窗平滑**：在线固定滞后平滑。

---

## 0. 通用环境

```bash
cd /home/whysad/实验数据处理/nav_ekf_dis-main/20260323nav_kf
source /opt/ros/noetic/setup.bash
source devel/setup.bash
```

Bag：

```text
/home/whysad/实验数据处理/prepared_bags/l3_mems_0611_2_nav_kf_input_with_156_3_range.bag
```

推荐回放（1 倍速）：

```bash
rosbag play /home/whysad/实验数据处理/prepared_bags/l3_mems_0611_2_nav_kf_input_with_156_3_range.bag \
  --start 500 --duration 1065
```

说明：

- baseline、纯 δp、因子图应分开启动，不要同时运行两个发布 `/gi_nav` 的 EKF；
- 因子图实验需要同一个 `rt_kf_dp_smoother.launch` 同时启动 δp EKF 和平滑器；
- 不要在 6 倍速下做正式指标（曾出现 IMU/消息丢帧导致 EKF 发散）。

---

## 1. 实验 A：Baseline（原始 range，无 δp）

配置：

```text
src/kfnav_gi/config/gi_config_baseline_l3_mems_0611_2.yaml
```

launch：

```text
src/kfnav_gi/launch/rt_kf_baseline_l3_mems_0611_2.launch
```

运行：

```bash
mkdir -p /tmp/uwb_exp/baseline
rm -f /tmp/uwb_exp/baseline/*nav.txt

roslaunch kfnav_gi rt_kf_baseline_l3_mems_0611_2.launch \
  dump_root:=/tmp/uwb_exp/baseline/
```

另开终端回放 bag：

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
rosbag play /home/whysad/实验数据处理/prepared_bags/l3_mems_0611_2_nav_kf_input_with_156_3_range.bag \
  --start 500 --duration 1065
```

结束后在 launch 终端 `Ctrl-C`。结果：

```text
/tmp/uwb_exp/baseline/<timestamp>nav.txt
```

注意：历史 baseline 配置 `gnss_timelength: 200`，纯 δp 配置是 `300 s`；
baseline 只能作为历史参考，严格同配置 raw-range 对照是 path_off（见历史报告）。

---

## 2. 实验 B：纯 δp EKF（不启动因子图）

配置：

```text
src/kfnav_gi/config/gi_config_dp_confirm.yaml
src/kfnav_gi/config/calib_dp_ned.csv
```

其中关键标志：

```yaml
uwb_comp_enable: true
uwb_batch_update: false
uwb_calib_file: calib_dp_ned.csv
```

运行（使用 phase2 launch，显式指定 δp 配置）：

```bash
mkdir -p /tmp/uwb_exp/dp
rm -f /tmp/uwb_exp/dp/*nav.txt

roslaunch kfnav_gi rt_kf_phase2.launch \
  config:=$(rospack find kfnav_gi)/config/gi_config_dp_confirm.yaml \
  dump_root:=/tmp/uwb_exp/dp/
```

另开终端回放 bag（同上）：

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
rosbag play /home/whysad/实验数据处理/prepared_bags/l3_mems_0611_2_nav_kf_input_with_156_3_range.bag \
  --start 500 --duration 1065
```

结束后 `Ctrl-C`。结果：

```text
/tmp/uwb_exp/dp/<timestamp>nav.txt
```

历史纯 δp 基准结果：

```text
full 7.27 / 7.98 m (H/3D)
eval735 8.50 / 9.33 m (H/3D)
```

---

## 3. 实验 C：δp EKF + 因子图滑窗平滑

### 3.1 单模式（当前配置 `prior_mode=1`）

配置：

```text
src/kfnav_gi/config/gi_config_dp_confirm.yaml
src/kfnav_gi/config/calib_dp_ned.csv
src/kfnav_gi/config/uwb_smoother.yaml   # prior_mode: 1（弱方向 EKF 先验）
```

运行：

```bash
mkdir -p /tmp/uwb_exp/dp_smooth
rm -f /tmp/uwb_exp/dp_smooth/*nav.txt /tmp/uwb_smoothed.csv

roslaunch kfnav_gi rt_kf_dp_smoother.launch \
  dump_root:=/tmp/uwb_exp/dp_smooth/
```

回放 bag（另一个终端）：

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
rosbag play /home/whysad/实验数据处理/prepared_bags/l3_mems_0611_2_nav_kf_input_with_156_3_range.bag \
  --start 500 --duration 1065
```

输出：

```text
/tmp/uwb_exp/dp_smooth/<timestamp>nav.txt   EKF 实时结果
/tmp/uwb_smoothed.csv                      因子图固定滞后平滑结果（20 s lag）
```

### 3.2 三组对照（EKF only / 起点先验 / 弱方向先验）

用途：

- `prior_mode=0`：窗口起点 EKF 先验，内部只有 IMU + δp 测距因子；
- `prior_mode=1`：窗口起点先验 + 内部只约束弱方向；
- `prior_mode=2`：旧版逐节点 EKF-shaped 先验，仅历史对比。

launch：

```text
src/kfnav_gi/launch/uwb_modes.launch
```

一键运行（约 18 分钟，1 倍速）：

```bash
cd /home/whysad/实验数据处理/nav_ekf_dis-main/20260323nav_kf
chmod +x uwb_fg/run_three_modes_full.sh
./uwb_fg/run_three_modes_full.sh
```

或者手动：

```bash
mkdir -p /tmp/uwb_modes
rm -f /tmp/uwb_modes/mode0.csv /tmp/uwb_modes/mode1.csv /tmp/uwb_modes/*nav.txt

roslaunch kfnav_gi uwb_modes.launch dump_root:=/tmp/uwb_modes/

# 另一个终端
rosbag play /home/whysad/实验数据处理/prepared_bags/l3_mems_0611_2_nav_kf_input_with_156_3_range.bag \
  --start 500 --duration 1065
```

输出：

```text
/tmp/uwb_modes/mode0.csv               factor graph + 起点先验
/tmp/uwb_modes/mode1.csv               factor graph + 弱方向先验
/tmp/uwb_modes/<timestamp>nav.txt      EKF only
```

CSV 最后两列为每次解算耗时：

```text
...,vd,opt_ms,solve_ms
```

---

## 4. 评估命令

### 4.1 单模式平滑 vs 历史 baseline/path_off/纯 δp

```bash
cd /home/whysad/实验数据处理/nav_ekf_dis-main/20260323nav_kf

python3 uwb_fg/eval_online.py \
  --smoothed /tmp/uwb_smoothed.csv \
  --dump-root /tmp/uwb_exp/dp_smooth
```

默认对照文件：

```text
baseline:
/home/whysad/实验数据处理/nav_outputs/uwb_comp_baseline_full_fix/1793970547nav.txt

path_off:
/home/whysad/实验数据处理/nav_outputs/uwb_comp_sb_long_path_off/1796042548nav.txt

纯 δp EKF:
/tmp/dp_confirm/1796901154nav.txt
```

### 4.2 三组对照

```bash
python3 uwb_fg/eval_online.py \
  --smoothed /tmp/uwb_modes/mode0.csv \
  --dump-root /tmp/uwb_modes

python3 uwb_fg/eval_online.py \
  --smoothed /tmp/uwb_modes/mode1.csv \
  --dump-root /tmp/uwb_modes
```

输出中：

- `smoother-run EKF`：本次 EKF only；
- `smoothed`：对应因子图模式；
- 输出窗口包括 truth 0–1005、0–750、750–1005、271–1005、eval 450–610、eval 450–570。

### 4.3 使用本次新跑的 baseline/pure δp 文件评估

如果希望和本次新跑的 baseline/纯 δp 对比，而不是历史文件：

```bash
# 先找本次生成的 nav 文件
BASE=$(ls -t /tmp/uwb_exp/baseline/*nav.txt | head -1)
DP=$(ls -t /tmp/uwb_exp/dp/*nav.txt | head -1)
EKF=$(ls -t /tmp/uwb_exp/dp_smooth/*nav.txt | head -1)

python3 uwb_fg/eval_online.py \
  --smoothed /tmp/uwb_smoothed.csv \
  --baseline "$BASE" \
  --dp "$DP" \
  --ekf "$EKF" \
  --dump-root /tmp/uwb_exp/dp_smooth
```

---

## 5. 实时性/耗时检查

节点日志：

```bash
grep "uwb_smoother timing" /tmp/uwb_exp/dp_smooth/launch.log | tail -20
```

CSV 统计（`opt_ms` 是第 11 列，`solve_ms` 是第 12 列）：

```bash
awk -F, 'NR>1 {if ($11+0 > mo) mo=$11+0; if ($12+0 > ms) ms=$12+0; n++}
         END {printf "n=%d max_opt_ms=%.1f max_solve_ms=%.1f\n", n, mo, ms}' \
  /tmp/uwb_smoothed.csv
```

验收目标：

```text
单次 solve_ms < solve_period（当前默认 1000 ms）
```

若超时：`node_dt` 0.2→0.5 → `window` 60→30–40 → `solve_period` 1→2 → ISAM2。

---

## 6. 三种 `prior_mode` 定义

| prior_mode | 内部 EKF 先验 | 用途 |
|---|---|---|
| 0 | 无；只用窗口起点先验 | 检查因子图自身收益 |
| 1 | 仅弱方向位置先验；强方向 σ≈1000 m | 推荐，抑制零空间漂移 |
| 2 | 每个节点 EKF-shaped 各向异性先验 | 旧版对比 |

所有模式：

- 节点初值来自 EKF；
- 窗口起点有一个完整状态先验；
- IMU 预积分和 δp 测距因子在窗口内独立重建；
- 零偏目前 `bias_fix: true`（使用 EKF 零偏）；
- `publish_lag=20 s`，输出不是实时当前状态。

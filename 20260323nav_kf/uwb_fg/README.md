# GTSAM 离线因子图（IMU 预积分 + δp UWB 测距）

用 GTSAM 4.2（pip wheel）实现 10 Hz 批处理因子图，验证 δp 补偿后的 UWB 测距能否与
IMU 预积分因子共存，并给出弱几何窗口下与 δp EKF 的对比。

> 详细实验结论见 `../../20261210_GTSAM因子图验证.md`。

## 数据准备

`export_fgdata.py` 从 bag 和两份 nav txt 导出 CSV。坐标统一为 NED（`uwb_gtsam_fg.py`
内部再转 ENU / z-up）。UWB 标定表使用 `range_calib` CSV（含 `anchor_id,b_init,dp_n,dp_e,dp_d`）。

```bash
python3 export_fgdata.py \
  --bag /path/to/l3_mems_0611_2_nav_kf_input_with_156_3_range.bag \
  --ref /path/to/1784029182nav.txt \
  --nav /path/to/dp_result_nav.txt \
  --calib /tmp/calib_dp_ned.csv \
  --out /tmp/fgdata
```

生成：

| 文件 | 列 |
|---|---|
| `truth.csv` | `t,pn,pe,pd,vn,ve,vd,qw,qx,qy,qz` |
| `ekf.csv` | 同上（作为对比的 EKF 轨迹） |
| `imu.csv` | `t,dtx,dty,dtz,dvx,dvy,dvz`（单采样增量，body FRD） |
| `range.csv` | `t,aid,px,py,pz,raw,c,dpn,dpe,dpd`（NED；`raw` 为原始距离） |

## 运行

```bash
# 纯因子图 + 已知（真值拟合）常值零偏
python3 uwb_gtsam_fg.py --start 450 --win 60 \
  --bias-acc -0.0685 0.0076 0.019 \
  --bias-gyr -0.00053 0.00008 -0.00002 --bias-fix

# 联合估计零偏（弱几何下不可靠，见报告）
python3 uwb_gtsam_fg.py --start 450 --win 60

# 各向同性 EKF 参考轨迹正则（简单，但不在方向上有区分）
python3 uwb_gtsam_fg.py --start 550 --win 60 \
  --bias-acc -0.0653 0.0114 0.0188 \
  --bias-gyr -0.00041 0.00002 -0.00004 --bias-fix \
  --ekf-pos-prior 10 --ekf-rot-prior-deg 5 --ekf-vel-prior 0.5

# 零空间形状的 EKF 状态保持（推荐）：弱方向 σ=2 m，可观测方向 σ=50 m
python3 uwb_gtsam_fg.py --start 550 --win 60 \
  --bias-acc -0.0653 0.0114 0.0188 \
  --bias-gyr -0.00041 0.00002 -0.00004 --bias-fix \
  --null-prior --null-sigma 2 --obs-sigma 50 --null-ratio 0.2 --null-window 10
```

`--null-prior` 对每个节点取前后 `--null-window` 秒的 LOS 信息矩阵
`J=Σu uᵀ`，特征分解后仅对弱方向（λ<ratio·λmax）加 EKF 位置先验，强方向
保持自由。这样既不会在零空间漂移，也不会阻止因子图在可观测方向平滑/修正。
C++ 源码版对应 `fg_batch.cpp`。

`--start` / `--win` 是相对真值起点、再偏移 `--cut`（默认 271 s，对应本实验评估时间轴）的窗口。
数据目录通过环境变量 `UWBFG_DATA_DIR` 或默认 `/tmp/fgdata` 指定。

## 模型与实现要点

- 状态：每个 10 Hz 节点 `Pose3`（body FRD → ENU）+ 速度（ENU）+ 单个常值
  `ConstantBias`（60–120 s 内真值拟合零偏稳定）。
- IMU：`PreintegratedImuMeasurements` + `ImuFactor`，重力 `[0,0,-9.81]`，z-up；
  `dv/dt`、`dθ/dt` 按 body 系输入。
- 测距：`r = ||p - P_peer|| + c + u·δp`，`u=(P_peer-p)/d`，δp 为 NED→ENU 后的常值；
  `gtsam.CustomFactor` + 解析 Jacobian。
- **注意**：GTSAM `Pose3::retract` 的平移切空间在 body 系，测距残差对平移的
  Jacobian 必须左乘 `R_body_enu`，否则优化会跑偏（这是调试中最关键的一个坑）。
- 优化：Levenberg–Marquardt，10 Hz 节点、60–120 s 窗口。

## 已知问题

1. 该 bag 在 450–610 s 大量时段只有 1–2 个有效锚点（id 1、4；id 3 偶尔出现且与
   id 1 方向接近）。两测距在 3D 中只约束 2 个方向，剩余一维零空间（常接近竖直），
   纯批处理因子图会沿零空间滑动：测距残差可以保持 ~0.2–2.5 m，而位置误差可达数十米。
2. 在弱几何窗口，联合估计 IMU 零偏会被零空间吸收，零偏不可辨（例如估出
   `ba_z≈0.11 m/s²`，真值拟合约 `0.019`）。纯因子图不要放开零偏先验。
3. 由于 IMU 存在刻度/时延/振动等未建模误差，“真值轨迹”在本因子图代价下并非最小值
   （例如 450–570 s：truth 初值代价 ~2.4e4，优化后 ~1e2）。这进一步说明仅靠
   IMU+UWB 在零空间内存在多解。
4. 因此因子图不能直接替代 EKF：需要 EKF 参考先验/边缘先验、零空间方向的显式先验
   （气压、ZUPT、更多几何多样锚点），或固定滞后平滑 + 零空间投影。


## 源码版 GTSAM（4.3）构建与本实验补丁

系统环境是 Ubuntu 20.04 + GCC 9 + Eigen 3.3.7，源码直接构建会依次遇到三个问题：

1. `gtsam/constrained/QpCost.h`：`QpCost(const GaussianFactor::shared_ptr&)` 的
   `factor ? *factor : throw ...` 复制了抽象基类。改为委托 `HessianFactor(*factor)`：
   ```cpp
   explicit QpCost(const GaussianFactor::shared_ptr& factor)
       : QpCost(factor ? HessianFactor(*factor)
                       : throw std::invalid_argument(
                             "QpCost: shared Gaussian factor is null.")) {}
   ```
2. 系统 TBB 4.4 没有 `oneapi/tbb/global_control.h`。配置时关闭 TBB：
   ```bash
   cmake -S /home/whysad/gtsam2.0/gtsam-develop -B /home/whysad/gtsam2.0/gtsam-build \
     -DCMAKE_BUILD_TYPE=Release -DGTSAM_WITH_TBB=OFF \
     -DGTSAM_USE_SYSTEM_EIGEN=ON \
     -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
     -DGTSAM_BUILD_UNSTABLE=OFF
   cmake --build /home/whysad/gtsam2.0/gtsam-build --target gtsam -j14
   ```
3. Eigen 3.3.7 没有 `Eigen::Vector<double, N>`（3.4 的别名）。
   `gtsam/nonlinear/WnoaFactorGraph.cpp` 中改为 `Eigen::Matrix<double, dim, 1>`。

构建完成后编译 C++ 离线工具：

```bash
cd uwb_fg
./build.sh
./fg_batch --data-dir /tmp/fgdata --start 550 --win 60 \
  --bias-acc -0.0653 0.0114 0.0188 --bias-gyr -0.00041 0.00002 -0.00004 \
  --bias-fix --null-prior --null-sigma 2 --obs-sigma 50 \
  --null-ratio 0.2 --null-window 10
```

C++（源码 libgtsam 4.3）与 Python 4.2 的结果一致（例如 550–610 s：
END 4.8/4.82 m，RMS 2.7/2.74 m），说明模型实现与版本无关。

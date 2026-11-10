# kfnav_gi 配置说明

## 运行用哪个

| 目的 | config | launch |
|---|---|---|
| **主补偿实验**（时间对齐/动态初始化/一致性/IGG/在线 δb/批量/解耦/恢复） | `gi_config_uwb_comp.yaml` | `rt_kf_phase2.launch` |
| **原始路径 / G1 基线复现**（`uwb_comp_enable=false`） | `gi_config_baseline_l3_mems_0611_2.yaml` | `rt_kf_baseline_l3_mems_0611_2.launch` |
| **默认/旧行为**（所有 UWB 补偿关闭） | `gi_config.yaml` | `rt_kf.launch` |

日常只需要记住：**跑补偿用 `gi_config_uwb_comp.yaml`，跑基线用 `gi_config_baseline_l3_mems_0611_2.yaml`。**

## 不要再复制 config

A/B 时直接改 `gi_config_uwb_comp.yaml` 里的对应几行（git 会记录差异），不要再新建 `*_g200.yaml` / `*_nocal.yaml` 之类。

历史实验快照放在 `config/archive/`，需要复现时用：

```bash
roslaunch kfnav_gi rt_kf_phase2.launch \
  config:=$(find kfnav_gi)/config/archive/gi_config_uwb_comp_g200.yaml \
  dump_root:=/home/whysad/实验数据处理/nav_outputs/repro_g200/
```

`launch/archive/` 里保留了对应的旧 launch，但功能已由 `config:=` 参数覆盖，平时不用。

## 常用 A/B 参数（都在 `gi_config_uwb_comp.yaml`）

| 变体 | 改动 |
|---|---|
| 全程等条件 g200 | `gnss_timelength: 200`；`uwb_dynamic_init_start_offset: 100.0`；`uwb_dynamic_init_duration: 60.0` |
| b=0 对照 | `uwb_calib_file: ""`；`uwb_dynamic_init_enable: false`；`uwb_online_bias_enable: false` |
| 开投影 | `uwb_batch_update: true`；`uwb_project_observable: true` |
| 关解耦 | `uwb_decouple_attitude: false` |
| 关恢复 | `uwb_gate_recovery_enable: false` |
| 相关 R 开关 | `uwb_range_corr_rho: 0.0 / 0.5` |

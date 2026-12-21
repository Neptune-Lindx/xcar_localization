---
name: test-skill
description: >-
  在 xcar_localization 上调试墙面卡尔曼参数并打分。用户说 test_skill、test-skill、
  调卡尔曼、调滤波参数、让轨迹更贴蓝线或减小停车波动时使用。
---

# test-skill

给 `include/wall_fusion.h` 里的过程噪声和观测标准差打分。位置没有直接观测，精度来自速度贴轮速、停车速度被按住、航向不被重力带偏。

## 打分

在仓库根目录：

```bash
.cursor/skills/test-skill/scripts/score.sh
.cursor/skills/test-skill/scripts/score.sh -DWALL_FUSION_R_WHEEL_MPS=0.02f
```

配置路径取 `config/wall_fusion.conf` 的 `reference_trajectory`。蓝线已减去第一点。读 stdout 里以 `SCORE` 开头的那一行：

| 字段 | 含义 |
|---|---|
| `rmse_m` | 红线相对蓝线的平面均方根，米 |
| `stop_med_cm` | 停车超过 1 s 的段里，0.6 s 之后相对本段最后 0.4 s 平均位置的最大偏离，取中位，厘米 |
| `stop_max_cm` | 上一项的最大段 |
| `end_m` | 末点距离 |
| `n_stop` | 停车段数，换数据后要和基线一致 |

## 可覆盖的宏

`-D` 只对带 `#ifndef` 的宏有效，数值带单位后缀，例如 `0.02f`。

- `WALL_FUSION_R_WHEEL_MPS`：轮速。过小会让停车时的大新息被 IGG3（k0=5，k1=15）抬高方差，速度收不住。
- `WALL_FUSION_ACC_NOISE_MPS2`：速度过程噪声。加大后轮速增益变大，比力少往位置里积。
- `WALL_FUSION_R_ZVU_MPS`、`WALL_FUSION_ZVU_MIN_COUNT`：零速。零速只拉速度，不拉位置。速度要先低于 `WALL_FUSION_ZVU_MAX_MPS` 才会做。
- `WALL_FUSION_R_YAW_RAD`：重力航向。过紧会在运动段把航向拉离陀螺。
- `WALL_FUSION_R_NHC_MPS`：侧向速度对 0。
- `WALL_FUSION_R_SCALE`：标度拉回 0。不要为了贴轨迹把它放宽，标度会吃掉路程。

一次只改一个宏，或改一组有同一理由的宏。先跑不加 `-D` 的基线。

## 采纳

同时满足才写回 `include/wall_fusion.h` 的默认值：

- `rmse_m` 低于基线
- `stop_med_cm` 不高于基线的 1.1 倍
- `cmake --build build --target wall_fusion_test` 后 `./build/wall_fusion_test` 打印 `ok`

两项互相牺牲时保持基线，在回复里写出两列数字。不要为了这一条日志连续改三个以上的宏。

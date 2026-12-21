# 最终版本的恢复范围

## 保留的成果

| 项目 | 文件 |
|---|---|
| 22 关节最终选用策略 | `checkpoints/policy_humanoid.onnx` |
| 75 维输入、动作和时序配置 | `configs/policy_humanoid.yaml` |
| 网络推理与观测拼接 | `source/berkeley_humanoid_lite_lowlevel/berkeley_humanoid_lite_lowlevel/policy/` |
| 路径适配、显式 PD、键盘与仿真 | `scripts/sim2sim/play_mujoco.py`、`source/berkeley_humanoid_lite/berkeley_humanoid_lite/environments/mujoco.py` |
| MJCF 及全部随附网格 | `source/berkeley_humanoid_lite_assets/data/robots/berkeley_humanoid/berkeley_humanoid_lite/` |
| 文档、PDF、图与数值脚本 | `docs/` |
| 历史最终验证输出 | `validation/mujoco-forward.log`、`policy-linearization.log`、`vmc.log`、`results.json` |
| 安装与运行入口 | `scripts/setup.sh`、`scripts/play.sh` |

策略 SHA-256：`d3f096eda1b2444afce193fed82b9e1fa6d0421cc9ec1d450c549c30163c3a36`。

## 本次发布核对

已按独立仓库根目录组织文件：无 Git 子模块、LFS 指针和指向旧项目的符号链接；运行必需的模型、网格、配置与策略随 Git 提交；源码由自身位置定位文件；依赖固定版本已核对网络发行包。`SHA256SUMS` 用于检查下载完整性，校验不等于证明仿真性能。

按发布者要求，本次没有重新运行仿真、训练或进行全新环境安装。`validation/` 是之前的测试记录，不是此次产生的运行结果。不同平台和 CPU/CUDA 发行变体可能有数值差异。

## 不包含的内容

不包含双轮足完整固件、原始工程压缩包、私有电机驱动或中间调试记录。双轮足保留说明文档及独立 VMC 数学验证。

不包含生成这份现成 ONNX 所需的完整训练履历、训练检查点或实机测试。任务配置和训练入口供源码阅读；本仓库承诺的恢复对象是最终选用策略的 MuJoCo 推理、键盘操控及配套资料，不声称恢复原始 PPO 训练过程。“最终选用”也不表示做过全部策略的统一最优性评测。

即使原电脑和整个旧工作区丢失，仍可通过克隆本仓库恢复上述文件；系统、Python 和公开依赖由网络安装。

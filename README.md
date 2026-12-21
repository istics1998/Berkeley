# Berkeley：最终全身策略与控制学习资料

本仓库保存最终选用的 Berkeley Humanoid Lite 22 关节全身 ONNX 策略、MuJoCo 模型、键盘控制程序及三篇学习资料。模型、网格和策略均是普通 Git 文件，不需要 Git LFS、子模块、旧电脑的目录或双轮足固件。仅保留这一套人形策略，未收录中间实验和其他候选模型。

## 从空电脑恢复

原生安装以 Ubuntu 22.04 x86-64、Python 3.10 为基准；安装入口也接受 3.11，但未重新测试。系统和 Python 依赖需要联网下载；CPU 无窗口仿真不要求 NVIDIA GPU、CUDA、Isaac Sim 或 Isaac Lab。

先安装系统工具：

```bash
sudo apt-get update
sudo apt-get install -y git python3 python3-venv libgl1 libegl1 libglfw3
```

Ubuntu 24.04 默认 Python 是 3.12，需要先准备 Python 3.10/3.11，安装时通过 `PYTHON_BIN=/path/to/python3.11` 指定。不要用不匹配的解释器创建虚拟环境。

克隆、安装并运行：

```bash
git clone https://github.com/istics1998/Berkeley.git
cd Berkeley
bash scripts/setup.sh
# 桌面窗口与键盘控制：
bash scripts/play.sh
# 或无窗口运行最终的前进命令：
bash scripts/play.sh --headless --duration 10 --velocity 0.5 0 0
```

窗口打开后先点击窗口，再用方向键行走、Q/E 转向、空格停止、Home 切换跟随。`scripts/play.sh` 总是使用本仓库虚拟环境，并自动定位仓库根目录。`scripts/setup.sh` 安装 CPU 版 PyTorch，随后检查依赖和发布文件；不启动仿真。

最终文件清单与恢复边界见 [REPRODUCIBILITY.md](REPRODUCIBILITY.md)。

如果不希望在宿主机准备指定 Python，可使用随库 Dockerfile（需要先安装 Docker，构建时联网）：

```bash
docker build -t berkeley-final .
docker run --rm berkeley-final
```

容器默认使用 CPU，运行同一条 10 秒无窗口命令；键盘图形窗口使用前述原生安装。Dockerfile 提供重建环境的入口，本次未进行容器构建或运行验证。


## 复现范围

| 内容 | 本包提供 | 验证边界 |
|---|---|---|
| 串联腿 VMC | 几何公式、独立 NumPy 脚本、固定随机种子 | 验证雅可比转置力映射；不包含完整固件、驱动、LQR 增益生成或实机验证 |
| 人形策略推理 | ONNX、22 关节配置、MJCF、网格与运行源码 | 可运行固定命令和键盘控制，记录仿真状态 |
| 策略局部线性化 | ONNX 数值差分脚本 | 检查小扰动下的一阶近似；不证明闭环稳定性 |
| PPO 训练 | 任务配置、训练与导出入口的源码快照 | 供核对原理；不包含完整 Isaac Lab 安装、训练检查点和原始训练日志，不宣称重现官方训练结果 |

## 阅读

- [第一篇：串联腿的 LQR、VMC 与执行控制](docs/双轮足与强化学习学习资料/01_平衡双轮足的LQR与VMC控制.md) · [PDF](docs/双轮足与强化学习学习资料/01_平衡双轮足的LQR与VMC控制.pdf)
- [第二篇：以伯克利人形为例](docs/双轮足与强化学习学习资料/02_从LQR到伯克利人形强化学习.md) · [PDF](docs/双轮足与强化学习学习资料/02_从LQR到伯克利人形强化学习.pdf)

- [配套知识：自动控制与机器人学基础](docs/双轮足与强化学习学习资料/03_配套知识_自动控制与机器人学基础.md)

使用 VS Code 打开本目录时，Markdown 默认进入预览，显示公式、表格和配图；双击预览正文可编辑源码。

## 环境

以下命令均在本目录执行。测试平台与版本见 `environment.json`，直接依赖固定在 `requirements.txt`。MuJoCo 无窗口推理使用 CPU，不要求安装 Isaac Lab。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

历史验证使用 Python 3.10.12，已从独立目录运行，不依赖原工作区路径。发布整理仅做静态完整性检查与依赖发行包核对，按要求未重新运行仿真或重新安装环境。CPU 安装入口与历史使用的 PyTorch 发行变体不同，尚未做新的执行验证。其他 Python、系统或依赖版本尚未验证。PyTorch 默认发行包可能较大，安装时应留足空间。`validation/pip-freeze.txt` 仅记录运行依赖及其已安装依赖版本，不是整台设备的环境清单。

只验证 VMC 时，可将安装命令替换为 `python -m pip install -r requirements-vmc.txt`。

## 运行

检查发布文件和 VMC：

```bash
python scripts/verify_release.py
python docs/双轮足与强化学习学习资料/examples/check_wheel_leg_vmc.py
```

VMC 脚本固定种子 2026，检查 100 组构型、两种差分步长。`l5=0` 对应本文机构；`l5=0.05 m` 是额外的几何公式检查。预期打印 `PASS`，误差应满足脚本中的绝对与相对容差。

运行 10 秒前进仿真：

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
python scripts/sim2sim/play_mujoco.py \
  --config configs/policy_humanoid.yaml \
  --headless --duration 10 --velocity 0.5 0 0
```

`--velocity` 依次为前进、横移速度（m/s）和转向角速度（rad/s）。终端输出每两秒状态及最终 `Simulation summary`；对照 `validation/mujoco-forward.log`。数值有有限精度与平台差异，不要求逐字节一致。进程正常结束只说明运行链可用，不能据此认定跟踪性能合格。

检查策略局部近似：

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python scripts/check_policy_linearization.py
```

键盘操作（需要图形桌面）：

```bash
python scripts/sim2sim/play_mujoco.py --velocity 0 0 0
```

聚焦仿真窗口，方向键行走，Q/E 边走边转，空格停止，Home 切换相机跟随。按键设置的命令会保持到下次按键。

## 文件与来源

- `docs/`：正文、PDF、配图及 VMC 数值验证，不含双轮足完整工程。
- `source/`：推理需要的 Berkeley 源码、模型及用于阅读的任务配置快照；不是完整训练工作区。
- `checkpoints/`、`configs/`：本次使用的策略与部署配置。
- `validation/`：本机验证输出与依赖版本。
- `SHA256SUMS`：发布文件清单；验证脚本不会读取或执行双轮足固件。

上游为 [HybridRobotics/Berkeley-Humanoid-Lite](https://github.com/HybridRobotics/Berkeley-Humanoid-Lite)。主仓库、资产及低层子模块的提交号见 `environment.json`。本包保留工作区已有的路径解析、无窗口运行与键盘控制改动；运行入口默认配置改为本包唯一提供的 22 关节模型。

ONNX 来自工作区已有文件，其 SHA-256 随包记录。未获得对应完整训练日志，因此本文中的训练配置不作为该 ONNX 的训练履历。

上游代码 MIT 许可和机器人资产 CC BY-SA 4.0 许可保存在 `licenses/`，来源与变更见 [NOTICE.md](NOTICE.md)。新增文档与脚本的公开授权范围由发布者确定；本目录整理不改变上游许可。

# 在另一台电脑上训练右臂 ACT

解压工作台下载的单个批次，进入能看到 `batch/` 和 `training/` 的目录。每批只含一个任务。不同批次分别解压。手动复制时，将含 `metadata.yaml` 的批次目录命名为 `batch`，从同一版部署包复制 `training` 到旁边。

## 1. 转为 LeRobot v3.0

在 Linux 上按 [OpenArm 转换说明](https://docs.openarm.dev/tutorial/training/) 准备官方 `openarm_dataset` 0.4.0 环境和 FFmpeg。用该环境的 Python 运行以下命令。

```bash
python -m training.convert batch dataset-v3 --train-split 0.8
```

转换器保留成功且有效的右臂轮次。默认按整轮顺序取前约 80% 训练，其余留作验证，数量四舍五入。小批次可能没有验证轮次。分拣时交替录制三种道具，保证两边都覆盖三类。两路视频、状态、动作和划分信息都在同一个 `dataset-v3` 目录中。

## 2. 试训并保存权重

使用 Python 3.12 和 LeRobot 0.4.4，选择与训练机器驱动匹配的 PyTorch。进入同一个解压目录，在独立训练环境运行。

```bash
python3.12 -m venv .act
source .act/bin/activate
python -m pip install 'lerobot==0.4.4'
python -m training.train_act dataset-v3 runs/first --dry-run
python -m training.train_act dataset-v3 runs/first --steps 1000 --batch-size 4 --device cuda
```

预检显示任务、训练轮数和验证轮数。训练程序读取 `meta/tasks.parquet` 判定任务，只向 LeRobot 传入训练轮次。默认模型首次运行可能下载视觉骨干权重。训练输出留在本地。每次新训练使用新的输出目录。无 GPU 时可先检查小模型流程。

```bash
python -m training.train_act dataset-v3 runs/check --smoke --device cpu --steps 2 --batch-size 2
```

## 3. 离线验证

使用训练时的同一份数据和对应的 `pretrained_model` 文件夹。示例使用 GPU 试训输出，CPU 流程检查时将 `runs/first` 改成 `runs/check`。若拷贝时未保留 last 链接，请指定实际步数目录。

```bash
python -m training.evaluate dataset-v3 runs/first/checkpoints/last/pretrained_model
```

输出验证轮数、帧数、七个关节和夹爪的平均绝对误差（弧度）。转换器生成的归一化统计覆盖整个批次，结果用于离线调试。正式评估另留独立采集批次。模型导回时复制整个 `pretrained_model`，包含配置、权重和预处理参数。实机动作执行仍需单独接入和验证。

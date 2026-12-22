# 在另一台电脑上训练双臂 ACT

在工作台选任务，展开「查看录制与导出训练批次」，点「检查全部轮次」后「合并导出合格轮次」。解压进入能看到 `batch/` 和 `training/` 的目录。每包只含一个任务。合并包中的 `sources.json` 保存新旧编号、批次号和倒水阶段起始帧。原始批次下载只供备份和排查，未经完整质检。

## 1. 转为 LeRobot v3.0

在 Linux 上按 [OpenArm 转换说明](https://docs.openarm.dev/tutorial/training/) 准备官方 `openarm_dataset` 0.4.0 环境和 FFmpeg。用该环境的 Python 运行以下命令。

```bash
python -m training.convert batch dataset-v3 --train-split 0.8
```

转换器保留成功且有效的轮次。双臂使用俯视、右腕、左腕三路视频，状态和动作均为 16 维，前 8 维是右臂，后 8 维是左臂，每侧按 J1～J7 和夹爪电机排列。旧版右臂包仍为 8 维和两路视频。两类数据分开解压、转换、训练，勿混用权重。默认按整轮顺序取前约 80% 训练，其余留作验证，数量四舍五入。小批次可能没有验证轮次。分拣时交替录制三种道具，保证两边都覆盖三类。视频、状态、动作和划分信息都在同一个 `dataset-v3` 目录中。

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
python -m training.evaluate dataset-v3 runs/first/checkpoints/last/pretrained_model --bundle act-review.zip
```

输出验证轮数、帧数、全部手臂关节和夹爪各自的平均绝对误差（弧度）。转换器生成的归一化统计覆盖整个批次，结果用于离线调试。正式评估另留独立采集批次。

将新生成的 `act-review.zip` 带回工作台。每次生成使用新文件名。在「模型与验证」导入 ZIP，核对任务，选择关节或夹爪，查看第一轮验证的前 500 帧以内的预测和示教曲线。统计误差使用全部验证帧。点击「设为匹配版本」，以后语音命中该任务时显示对应版本。工作台只读取报告并保存模型包，不执行推理或运动。

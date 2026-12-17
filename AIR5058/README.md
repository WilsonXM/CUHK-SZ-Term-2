# 双 UR5e 空中交接

左臂从桌面抓起蓝色长方体，保持夹紧并移到双臂共同可达的空中位置。右爪从上方接近另一端。当两个夹爪各有两指接触物体、物体悬空且速度足够低，这些条件持续 0.20 秒后，左爪才松开并向上退出。右臂单独搬运至绿色区域，放下物体后抬升、返回。

## 启动

在 Windows 上双击 `run.cmd` 运行一轮。启动器依次检查当前目录的 `.venv`、上一级目录的 `.venv` 和 PATH 中的 Python。窗口显示当前阶段、各爪接触物体的手指数、视觉丢帧或抓取故障。运行结束后窗口自动关闭。

在新机器上，使用 Python 3.13 和支持 OpenGL 的图形环境。在本文件所在目录打开 PowerShell，执行以下命令。

```powershell
py -3.13 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\run.cmd
```

指定随机种子或尝试视觉丢帧可用 `.\run.cmd --seed 4 --dropout-prob 0.2`。默认种子为 0，位置噪声标准差为 0.001 米，偏航噪声标准差为 0.002 弧度，额外丢帧和主动松爪概率默认为 0。

## 随机初始化与运行中扰动

每轮开始时，物体和目标区域分别在下表范围内独立均匀采样 X、Y 偏移和偏航角。Z 不随机化。使用相同版本和相同种子可重现初始场景。新版本的采样方式已从三个离散值变为连续均匀分布，与旧版同编号种子不再对应相同场景。

| 对象 | 名义中心 (X, Y)，米 | X、Y 各自偏移 | 偏航角 |
| --- | --- | --- | --- |
| 蓝色物体 | (−0.27, −0.16) | ±7 cm | ±25° |
| 绿色目标区 | (0.15, 0) | ±5 cm | ±20° |

日志中的 `uniform_pose_half_ranges` 保存位移范围（米）和角度范围（度），实际采样的 `initial_yaw` 与 `target_yaw` 以弧度记录。

- 每次取得观测时，对三轴位置和偏航分别叠加独立的零均值高斯噪声。
- 左爪抓稳前，相机每 0.1 秒尝试采样一次，每次以 `--dropout-prob` 的概率跳过检测。已有估计时沿用上次结果。若开始后一秒仍未取得首次有效观测，任务以 `FAILED_DETECTION` 结束。CSV 的 `dropout` 也包含实际检测失败，首次成功检测前的等待没有写入轨迹。
- 每轮以 `--fault-prob` 的概率安排一次强制松爪。从抬升、移向交接点、放置三个阶段等概率选一，触发时刻在该阶段第 100–349 个仿真步间离散均匀抽取。前两个阶段松左爪，放置阶段松右爪。失去接触时记录 `FAILED_GRASP_FAULT`。以 `fault_triggered` 判断实际触发，不能只看预选的 `fault_condition`。

例如 `.\run.cmd --seed 2 --dropout-prob 0.2 --fault-prob 0.2` 同时启用两类扰动。两项设置分别针对每次采样和每轮任务，不代表总失败率。

## 无窗口测试

激活对应的 Python 环境后运行以下命令。即使不开窗口，ArUco 识别仍需渲染摄像头图像。

```powershell
python tools/dual_ur5e_with_gripper_camera.py --help
$batch = Get-Date -Format yyyyMMdd_HHmmss
0..9 | ForEach-Object {
    python tools/dual_ur5e_with_gripper_camera.py --quiet --seed $_ --log-dir "logs/batch_$batch"
}
```

每次运行默认创建独立的 `logs/run_*` 目录。显式指定 `--log-dir` 时，路径相对于本项目根目录，同目录的相同种子将覆盖旧结果。

- `result_N.json` 记录任务结果、交接高度、连续稳定共同抓握时长和最终三维位置误差（米）。`FINISH` 要求两爪均已退出接触、物体速度低且中心距目标小于 25 毫米。未限定最终偏航误差。
- `log_N.csv` 每 0.1 秒及状态切换前记录一次。坐标和末端位置误差以米计，偏航以弧度计。`left_contacts` 和 `right_contacts` 各为 0 到 2，表示接触物体的手指数。`left_closed` 和 `right_closed` 表示闭合指令。
- `--dropout-prob` 控制抓起前每次相机采样的丢失概率。`--fault-prob` 控制本轮是否在抬升、向交接点移动或放置期间强制松爪。故障实验可能在物体落桌前因失去接触而终止。

## 文件与传感方式

| 路径 | 用途 |
| --- | --- |
| `tools/dual_ur5e_with_gripper_camera.py` | 入口、场景随机化、观测、日志与窗口 |
| `tools/handover.py` | 交接状态、抓握确认、放置和超时处理 |
| `tools/control.py` | Mink 逆运动学、偏置力矩补偿和指垫接触检测 |
| `tools/aruco_pose_estimation.py` | 顶置相机的 ArUco 位姿估计 |
| `models/` | 任务场景与标记图 |
| `third_party/` | MuJoCo Menagerie 的 UR5e 和 Robotiq 2F-85 模型、网格及各自的 LICENSE |

初次抓取使用相机识别。抓稳后沿用仿真位姿加测量噪声的方案，接触、速度和最终评价来自 MuJoCo。运行时仅控制关节和夹爪，物体由接触物理带动。

本说明用于本地调试。课程要求禁止直接提交 AI 生成内容。

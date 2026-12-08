# 本地复现实验改动

## 2026-12-08 复现环境稳定性修复（待整体验收）

此工程基线保留 Isaac Sim 6 和必要接口适配，并明确区分工程稳定性修复、实验参数以及作者原始源码。它不是“只换 Isaac 版本、其余逐字节一致”的版本，也尚未通过本次完整验收。原作者源码对照另行保留，不与本基线成绩混合。

| 稳定性项 | 当前范围 | 验收状态 |
| --- | --- | --- |
| NVIDIA EGL / GPU 故障 | 启动器传入所选仿真 GPU 的物理 PCI；局部规划器核对实际 EGL 设备并输出绑定日志。明确的 GPU 故障标记使本轮按无效结果结束，沿用既有重试策略 | **pending_validation**；编译或日志解析检查不等于飞行稳定性验收 |
| 同步帧队列 | 默认最多等待 1 个完整 RGB/深度/位姿同步帧组，满时丢最旧组；不拆分各传感器消息 | 已有实现；改变负载下消费的帧序列，须记录队列配置和丢帧情况 |
| 轨迹 TF 时间戳 | 按输入轨迹时间戳做坐标变换，保留 0.1 秒 TF 等待和失败日志 | 已有实现；继续检查外推失败及轨迹接收情况 |
| 空深度诊断图 | 仅在有有限像素时调用显示归一化；全无效像素仍按原颜色规则画诊断图 | 已有实现；不修改建图深度或相似度数值，不代表无效深度本身已修好 |
| 轨迹合并时间检查 | 保留既有 `min_time` 拒收检查；本次 lookahead 时间戳关联 path anchor 的新草稿已撤回，未部署 | 现用控制器及轨迹库未因此修改；新草稿为 **withdrawn_not_active** |
| 视差扩展 shader 边界 | 水平 dispatch/写入按实际输出图尺寸限制；水平与垂直整数循环提前裁剪到有效像素。保留有效像素公式、2m 膨胀半径及 NaN/Inf 转整数的既有行为 | 有限整数区间等价检查及同场景 700 秒验证通过；不等于所有几何退化输入都已处理 |

`source_snapshot.json` 补入帧队列、深度显示、mapping server、轨迹库及头文件、控制器、局部候选发布源码和两份视差扩展 shader。现有 `session.json` 新增 `reproduction_stability_profile` 和 `runtime_observations`：源码存在性不是运行证据；EGL、headless、队列配置只在本轮日志出现明确标记时记为观测到，未出现则保持 `not_observed`。headless 声明另存为 `simulator_execution.headless_declared`，不以声明替代实际启动证据。`PLANNER_GPU_BOUND` 的 requested/actual PCI、render node 和 renderer 写入 `local_planner_execution`；旧 Renderer 日志不会清除 PCI 字段。`PLANNER_GPU_FAULT` 保留第一次完整故障详情并令 launcher 失败退出，不把故障后的缓存轨迹当作有效实验成绩。GPU 首点一致性检查只覆盖每条候选首点 xyz，不证明整条候选或碰撞分类正确。

实验配置独立记录在 `experiment_configuration`。当前脚本保存的体素航点阈值是 **5m**，作者原值为 **3m**；这是参数差异，不是稳定性补丁。MACVO 与随机规划器当前默认开启，实际是否运行仍需结合进程与日志。此次记录/文档更新没有修改这些参数、任务、起点、预算、评分规则或模块开关。

本次服务器验收：`ConstructionSite / P1 / biotoilet / voxel`，导航 700.016 仿真秒、1435.201 现实秒、345.254m、1/7，正常到预算并完成清理。实际 EGL 设备为所选 GPU 1（PCI `0000:21:00.0`），Isaac headless、帧队列容量1/丢旧保新均由运行日志确认。轨迹接收持续到1725次、拒收5次；未复现之前 GPU 超时后的永久拒收。该记录仅为工程验证，不作为完整1800秒消融成绩。中间存在后来恢复的慢移片段，其完整导航机制尚未确定，不能写成“全程无问题”。故障前异常循环是否为触发 Xid 的实际 atomic 获胜像素也尚未证实。验证源码哈希、实际 ELF、旧故障证据和补丁统一保存在仓库外的 `raven-validation/stabilized-baseline-20261208/`。本次未提交 Git、未同步本机、未重启正式批次。

## 2026-12-06 启动超时与飞控短暂失联处理

辅助容器启动不再使用通用的 30 秒超时直接判失败。启动请求最多等待 120 秒；即使命令超时，也在总计 180 秒内复核容器 ID、挂载、运行状态和 `docker exec /bin/true` 就绪检查。不会重复提交启动请求，也不会因容器名相同就接管其他仓库的容器；实际等待过程写入 `session.json`。

MAVROS 报告 `connected=false` 时的 `armed=false` 和空模式不再直接当作 PX4 真的解除锁定。记录器沿用既有 `--data-timeout` 数据等待窗口（当前 60 秒现实时间）等待恢复，不另设更短的失联截止线，期间继续原仿真预算、保存轨迹，但暂停目标到达判定。恢复必须确认连接、解锁和 OFFBOARD；超过既有数据时限的失联、连接正常时确认解除锁定/退出模式、时钟倒退或长期数据中断仍是无效轮次。断连及恢复写入事件与结果元数据；导航算法、模型、模块开关、评分距离和预算参数不改。

对比队列仍每个组合最多尝试 3 次，耗尽后跳过继续；Docker 查询/清理暂时失败则持有运行锁退避复核，避免重叠启动。`--carry-valid-from 旧批次目录` 用于维护修复后新建同配置批次：仅允许已列明的启动/监督/记录文件差异，核对协议、场景、镜像和有效结果哈希；完整复制有效记录并保留原版本，其余组合重新尝试。旧批次不改写，混合运行版本在汇总中标明。故障注入测试覆盖容器迟启动、短暂及持续断连、真实模式变化、数据断流、重试上限、清理恢复、结果复用和版本差异拒绝。

## 2026-12-06 起点纠正与验收状态

可见 USD 网格复核确认，原 ConstructionSite/P3 `(-10, 33.5)` 位于 Building01 内，头顶第一层楼板的世界高度约 3.206 m；原 AbandonedFactory/P2 `(-32.43, -45.5)` 位于屋顶下。原碰撞扫描通过不代表露天起点验收通过，不能把这些轮次的异常当作算法得分。旧数据不修改，修订后的坐标不与旧坐标合并统计。

`run_batch.py` 将这两个点分别改为室外道路 `(34, -4, -0.22729)` 和通道 `(-2.43, 34.5, 0.6081)`，姿态保持原值。中心及四角的可见网格竖直交点检查没有头顶建筑；各点保留旧坐标、修订编号和检查哈希。选点不读取目标标注或使用策略得分。ConstructionSite 的新点短测因起飞未确认、里程计跳变及仿真/飞控数据中断而未通过；AbandonedFactory 新点尚未做飞行短测。两点都不能据此宣称正常导航已经验证。

算法对比入口读取同一份起点目录，四种方法使用相同坐标。异常尝试清理前，将原因和日志摘要写入批次 `summary.json`，并将有限长度的日志、遥测和完整结果元数据保存到单个 `diagnostics.zip`，与有效轮次分开。未改导航算法、模块开关、任务、仿真预算或评分规则。

此 fork 保存截至 2026-11-19 的本地源码和配置改动，保留原项目历史、作者与许可证。它不是已经完成论文指标复现的版本。

## 与原仓库的比较基线

发布前已 fetch 并检查：以下本地基线与相应上游分支一致，均无领先或落后的提交。改动在这些基线上单独提交。

| 仓库 | 上游分支 | 原始提交 | 本 fork 发布分支 |
| --- | --- | --- | --- |
| [castacks/RAVEN](https://github.com/castacks/RAVEN) | main | `4f4aaae9ae8a177b7ea403c1f4bf39967174585a` | main |
| [castacks/AirStack](https://github.com/castacks/AirStack) | raven | `278acbffaf748cd6e0102b3a25cfea544e031c83` | raven |
| [seungchan-kim/RayFronts](https://github.com/seungchan-kim/RayFronts) | raven | `8d838d79e444a035b71865034e4c33020b981fc8` | raven |
| [seungchan-kim/LVLM](https://github.com/seungchan-kim/LVLM) | main | `7e5c652f4c56a4a7f2fe77940d79bf20898dae69` | main |

主仓库的三个子模块地址指向 `nagisa1201` 下的 fork，并固定到包含本地改动的提交。AirStack 内部未修改的子模块继续使用原地址和固定提交。

## 获取和启动

```bash
git clone --recurse-submodules https://github.com/nagisa1201/RAVEN.git
cd RAVEN

# 只预览构建步骤。
./build_raven_images.sh --dry-run
# 按需编辑此脚本顶部配置，再构建。
./build_raven_images.sh

# 编辑场景、任务、LVLM、显存保护、起飞和评估参数。
${EDITOR:-nano} run_raven_experiment.sh
./run_raven_experiment.sh --dry-run
./run_raven_experiment.sh
```

构建入口统一执行 RayFronts 镜像/C++ 扩展、AirStack Robot/Isaac Sim 和可选 LVLM 的构建步骤。宿主依赖安装和场景下载默认关闭，分别由 `INSTALL_HOST_DEPS`、`DOWNLOAD_SCENES` 控制；首次使用仍需准备 NVIDIA 驱动、Container Toolkit、Docker 权限、场景和模型下载所需网络。AirStack Dockerfile 使用 BuildKit 的缓存挂载语法，构建该部分需要可用的 BuildKit/Buildx 环境。Docker 存储目录由宿主 Docker 配置决定，脚本不迁移 Docker 数据。

也可以直接运行 `python3 launch_raven_console.py --help` 查看所有参数。终端统一打印各组件输出；Ctrl+C 保存本轮结果并停止启动器管理的容器。日志默认为 `~/.cache/raven/console/<时间>/`，包含 `all.log`、组件日志、`result.json` 和 `trajectory.jsonl`。原 tmux 启动入口仍保留。

## 独立实验记录与绘图

记录、原有单轮评分、对比结果汇总和绘图集中在 `raven_experiment_recorder.py`。统一启动器在仿真启动前接入记录器，退出时保存 PNG/PDF；不需要修改 RayFronts、LVLM 或 AirStack 的算法代码。结果默认存到 `~/.cache/raven/`，不写入源码目录。

- `session.json`：场景、方法、实验类型、任务类别、任务阶段、参数、版本和设备信息。
- `source_snapshot.json`：相关本地源码及哈希，保留未提交改动对应的配置。
- `ground_truth_goals.json` / `.csv`：本轮目标实例编号、类别、场景世界坐标和导航 map 坐标、包围盒尺寸与姿态；JSON 另存标注快照、SHA256 和坐标变换。来源是仓库的场景标注，不是检测器预测或在线测量；只供评价及绘图。
- `flight_trajectory.jsonl`：每条收到的里程计消息，包括时间戳、位置、姿态、速度、任务名称/阶段、导航策略及飞行状态。未对原始数据降采样。
- `waypoints.jsonl`：每次收到的完整全局路径，保留各航点和消息时间戳；重复发布也记录。
- `events.jsonl`：任务变化、Ray/Voxel/Frontier/LVLM 策略、Pause 等飞行状态、到达目标及异常事件。
- `tasks.csv`：任务阶段索引和可用评分；没有评分器提供结果的阶段留空，不把任务切换当作成功。
- `flight_overview.png` / `.pdf`：全程二维/三维轨迹、目标包围盒及编号、高度曲线和任务/状态时间轴。目标绿色表示评分器已记录到达，红色表示未记录到达。绘图可抽样，原始记录仍完整。

按[论文 IV-B 与附录 A5](https://arxiv.org/html/2509.23563v1#S4.SS2)，I 为单类别（可能多个实例），II 为多个类别同时搜索，III 为先找到第一类的至少一个实例，再公开第二类，保留地图。三类是不同任务协议，不是三次随机重复；用 `REPEAT_INDEX` / `--repeat-index` 单独标记重复编号。

统一启动器支持 `--task-type III --task 第一类 --next-task 第二类`，要求启用评估。第二类不会提前发给规划器，第一阶段到达后才通过现有 `/input_prompt` 接口公开；收到实际任务发布确认后才对第二类评分。地图、仿真、轨迹和预算不重置。总 Progress 的 M 是两类实例的并集；第一阶段找到一个实例只触发目标公开，不等于整轮全部成功。已有的距离阈值、预算和单轮安全结束规则保持原样。非法类别组合和缺少第二阶段目标会在启动前报错。

ConstructionSite 可直接选择论文中的任务，例如：

```bash
# 单类别；只预览，不启动
bash run_raven_experiment.sh --task-type I --task 'cabling winches' --dry-run
# 多类别同时搜索
bash run_raven_experiment.sh --task-type II --task 'orange towercrane, forklift' --dry-run
# 顺序双类别；当前标注文件把论文的 bio toilet 写作 biotoilet
bash run_raven_experiment.sh --task-type III --task 'cabling winches' --next-task biotoilet --dry-run
```

实际消融使用 `bash run_raven_experiment.sh --ablation full|voxel|ray|voxel-ray`（选其中一个值）。四组分别启用体素＋射线＋LVLM、体素、射线、体素＋射线；每组均保留前沿探索作为后备。只有 full 启动 LVLM 进程，四组共用建图和图像编码器。该参数自动设置实验类型、配置标签并记录实际行为列表；单独填写 `VARIANT` 仍只是标签。算法对比使用独立的 `run_raven_comparison.sh`，可选单个方法或四方法队列；见下文。单轮入口的默认任务、预算及评分参数未变。

2026-11-29 的完整 Type I 消融计划为 192 轮，Type II 为 144 轮。正式批次入口统一为仓库根目录 `run_batch.py`，不再依赖缓存目录中的源码。顶部 SELECT_* 配置与命令行参数选择场景、任务、起点和消融；默认保留用户选择的 RetroNeighborhood / house / P1–P3 / 四种消融（12 轮）。三个起点和几何检查、场景版本的来源哈希保存在同一文件中，原始碰撞候选扫描和性能诊断脚本不属于运行依赖。起点不是作者公开坐标；每轮重置地图和仿真。结果仍写在仓库外的 ~/raven-experiments，原始数据不上传。旧缓存版批次不保证能通过新版严格续跑检查；不要把旧配置结果改称新版结果。运行状态以每轮结果为准，计划轮数不等于已完成轮数。

记录器自身不因 Pause 或任务变化结束；场景何时停止由启动器/任务控制器决定。原有评估在 Pause 等飞行模式改变时会结束本轮，因此跨人工 Pause 的长任务应使用下述独立记录模式。

对已经通过其他入口运行的连续多任务场景，可独立旁路记录：

```bash
python3 raven_experiment_recorder.py record \
  --scene ConstructionSite --experiment-type ablation --task-type III \
  --method raven --variant full \
  --spawn -30 -1.5 0.07 0 0 0 1
```

此独立 `record` 命令只订阅现有 ROS 消息，不启动场景、不切换任务、不控制飞行；此模式的 `--task-type` 和 `--variant` 仅为标签。Ctrl+C 只结束旁路记录，不停止仿真。该模式没有接入任务控制器评分时，K/Progress 保持空值，保留原始数据供后续评分。

重新绘图：`python3 raven_experiment_recorder.py plot /完整路径/运行目录`。宿主缺少 matplotlib 时使用现有 `rayfronts:desktop` 离线镜像绘图，禁止拉镜像或安装依赖。算法状态取自 `/mode_text`，没有发布该话题的实现记为 `unknown`，不会按方法名称臆测当前状态。记录坐标来自 MAVROS 里程计估计，不是仿真真值。

## 保存的功能改动

### 主仓库（发布整理前 5 个源码文件）

- `launch_raven_console.py`：前台统一日志、容器状态与 GPU 监控、任务发布、可选 LVLM、自动起飞/规划、启动互斥、失败清理、按轮记录和结束条件。
- `run_raven_experiment.sh`：集中配置场景、任务、位姿、预算、评分半径、航点半径、显存保护及各启动开关。
- `build_raven_images.sh`：统一镜像构建、C++ 扩展编译验证和构建日志，支持 dry-run，省略旧 Docker 不支持的 `--progress` 参数。
- `start_rayfronts.sh`：检查现有容器挂载并复用容器，持久化模型缓存。
- `launch_raven.sh`：原 tmux 入口调用新的 RayFronts 启动辅助脚本。

自动起飞等待 PX4 pre-arm 检查、真正解锁、起飞完成和路径就绪；飞控状态消息乱序时有同步等待。一旦看到解锁或空中证据，就不再重试解锁。

### AirStack（14 个文件）

- `robot/docker/Dockerfile.robot`：pip 重试/缓存、SymPy 安装兼容、保留 MACVO 所需 matplotlib 并处理 mpl_toolkits 冲突。
- `simulation/isaac-sim/docker/Dockerfile.isaac-ros`：PX4 浅克隆/重试、独立 Python 构建环境、NuttX tag 元数据、Isaac Sim 依赖版本兼容。
- 感知和全局规划 launch XML：增加 MACVO 与随机规划器的环境开关。
- `robot.rviz`：LiDAR QoS/显示、MACVO 话题路径、语义体素改为点显示。
- 9 个场景启动脚本：`RAVEN_HEADLESS` 控制观察窗口，移除旧 `airlab.pegasus` 扩展加载；RetroNeighborhood 另降低观察窗口分辨率。相机和 LiDAR 传感器渲染仍保留。

### RayFronts（3 个文件）

- `rayfronts/behaviors/voxel_behavior.py`：体素到达半径可通过环境变量设置，源码默认 3m；当前单轮脚本设置 5m，属于明确记录的实验参数差异。
- `rayfronts/visualizers/base.py`：深度图没有有限像素时跳过空张量归一化，保留诊断图。
- `rayfronts/utils.py`：已撤回二维矩阵乘法/分块省显存改写，恢复作者原相似度计算。不能概括为所有行为文件逐字节一致：体素半径配置、行为选择入口及 Frontier 空输入保护等差异须查看各轮源码快照；作者比较基线仍为 `8d838d79e444a035b71865034e4c33020b981fc8`。

### LVLM（2 个文件）

- `Dockerfile`：固定 `transformers==4.48.3`。
- `baseline.py`：保留本地增加的可执行权限，文件内容未改。

本次发布整理另增加缓存忽略规则、本说明、README 入口，并更新 `.gitmodules` 和子模块提交指针。

## 当前实验参数与评估边界

`run_raven_experiment.sh` 当前保存 ConstructionSite / `cabling winches`，开启 LVLM、Isaac 窗口、自动起飞和规划。2026-11-29 按用户要求恢复作者的模块默认：MACVO 与随机规划器均启动；Python 直接入口也采用同一默认，只有显式 disable 参数才关闭。单次入口默认预算为 600 秒仿真时间，现实时间保护上限为 10800 秒；真实目标包围盒评分半径 6 m，体素候选航点到达半径当前为 5 m，区别于作者原值 3 m（其他行为各自原阈值未改）。当前显存保护开关为 **false**；需要时将 `ENABLE_VRAM_PROTECTION=true`，阈值由 `MIN_FREE_VRAM` 设置。

恢复模块默认只影响后续启动，不给正在运行的节点发送指令。已启动的四组批次仍持有旧版本哈希，会在当前轮自然结束后拒绝启动下一轮；应以新输出目录重新启动统一开启这两个模块的四组实验，不能把旧配置 full 与新配置消融直接混为一组。外部批次脚本同步检查实际结果的 `macvo_enabled=true` 和 `random_walk_enabled=true`。原 AirStack launch XML 的默认本来就是开启，无需改其算法或启停服务；本次撤回的是统一启动器中的默认关闭。共享算法对比入口也继承模块默认，不再因保留随机规划器而强制报错；若显式关闭，必须在结果中保留该配置差异。

2026-11-29 长时间消融队列按用户要求统一覆盖为 1800 仿真秒，长时间队列使用 21600 秒现实保护上限（6 小时，兼顾较慢场景），保留同一次运行的 600 秒成绩截点（不是独立重跑）。先 Type I、再 Type II；4 场景 × 3 个几何检查过的起点 × 4 配置，共 192 + 144 轮。任务组合来自论文 Table A.3；起点为本地几何筛选，不能声称完全复现作者起点。批处理和输出均位于仓库之外，不与算法对比入口混用。

场景资源检查说明由 `.raven-offline/resource_status.json` 存放在被忽略的场景数据目录，并复制到每轮 session/result：RetroNeighborhood 缺 51 项车辆纹理，AbandonedFactory 缺 1 项地面材质；用户明确允许按公开资源运行并标注，缺失没有伪装为完整。RetroNeighborhood 的 14 处路径已指向原包中真实存在的 MDL 文件，没有替换纹理或几何。

四个场景启动器关闭默认的多 GPU 渲染协调，保留物理步长、传感器、画面质量和窗口。GPU 由 Kit 按 DISPLAY 自动选择；指定错误 GPU 会导致 Vulkan presenting queue 错误，不能按 nvidia-smi 的序号猜测显示卡。`RAVEN_SIM_MULTI_GPU=1` 可恢复原多卡行为；具体提速效果以每轮 `/clock` 与现实时间测量为准。

Progress 按真实目标实例去重计数。评分条件是估计位置到真实目标有向包围盒的三维距离不超过评分半径。候选航点到达阈值与此独立。预算和距离均为本地验证配置，不能声称是论文作者的原始参数；结果中标记 `paper_exact_reproduction=false`。没有碰撞成功认证或 oracle 最优路径，因此不提供已验证的 PPL。

## 验证记录与已知问题

### 2026-11-29 原算法恢复与悬停复核

- r7 的 voxel、ray、voxel-ray 原始记录保留，标为待复核并排除组间成绩。voxel-ray 的长里程是悬停抖动累计；独立 15 秒订阅确认 Global Plan 已生效，但可行候选为零、实际局部轨迹消息为零。此前仅凭调试 marker 的命名判断规划器有效是不充分的。
- 恢复原算法后的 ConstructionSite/P1/blue tarp/voxel-ray 短诊断：120.032 仿真秒、243.001 现实秒、93.269 m、到达 1/2。实际观察到起飞完成后发送 Global Plan，15 秒内收到 17 条局部轨迹。此结果验证该轮能导航，不证明旧轮局部轨迹全部被拒绝的原因已消失，也不能把恢复相似度实现当作已证明的根因修复。
- 只在独立记录器中增加候选点数、实际局部轨迹消息及空间位移证据。持续 60 仿真秒停留在 0.5 m 范围、没有局部轨迹且规划器报告卡住/无可行候选时，停止为 `navigation_review_required`，批次等待复核，不作算法失败。该审查条件不下发航点、不触发 Rewind、不改变算法和评分预算；早停轮不能纳入完整预算成绩。
- 自动启动仍只执行起飞确认后 Global Plan。原作者行为树的 Global Plan 分支没有 Stuck→Rewind，未擅自切换为自主探索。独立只读探针放在仓库外缓存，支持 15 秒简洁检查，不需要等整轮结束。

### 2026-11-29 第二轮性能定位（以实际数据而非时钟推进判定）

新增的持久修改仅为：Pegasus `vehicle.py` 缓存 CPU NumPy 物理状态视图；`multirotor.py` 合并四旋翼及机身力/力矩提交、合并旋翼视觉 DOF 更新；四个场景启动器启用物理 Fabric 数据通道，并对单架飞机使用 0 个 PhysX worker（主线程执行，减少每个 250 Hz 步的线程同步）。记录器将两个物理接口源文件纳入每轮源码快照。GPU 物理路径保留原有接口；没有更改推力曲线、阻力、物理步长、碰撞几何、相机/LiDAR 参数、导航算法、任务、起点或评分。

测量在同一 ConstructionSite / P1 / blue tarp / full / seed17 / headless 配置下进行，均为独立诊断轮，不混入正式消融结果：

| 阶段 | 导航仿真秒 / 现实秒 | 实时倍率 | 限制 |
| --- | --- | --- | --- |
| 修复前，轻量计时 | 60.000 / 180.203 | 0.333 | 有方法计时 |
| 缓存 NumPy、批量力与旋翼更新 | 60.048 / 145.001 | 0.414 | cProfile 只在导航前短时开启 |
| 再启用 Fabric | 60.048 / 128.001 | 0.469 | 导航期间有 8 秒 native 采样，不能称无仪器基准 |
| 再使用 0 个 PhysX worker | 60.016 / 114.600 | 0.524 | 有轻量计时及只读传感器检查 |
| 最终代码干净复测 | 60.048 / 115.001 | 0.522 | 无计时/采样/异步渲染/固定 CPU 绑定，飞行 54.96 m，传感器与清理通过 |

- 原主线程约 92% 忙，PX4 等待约占 1%；原多旋翼更新每个物理步约 2.9 ms，批量接口后约 0.43–0.48 ms。8 张 GPU 不能自动并行这条 Python/场景更新主循环。
- 360 组旋翼/力矩/关节顺序测试和 100 组状态等价测试通过；显式 stage ID、视图复用及重建测试通过。Isaac 6 必须传入明确 stage ID；首次默认 -1 的候选测试失败并被停止，不作为成功结果。
- Fabric 的 37 次采样中，渲染机身与物理位置误差为 0；传感器相对机身安装偏移的最大变化小于 0.01 mm。独立 20 秒 ROS 检查收到约 60 Hz/仿真秒的 480×300 双目及深度、10 Hz/仿真秒的 LiDAR、30 Hz/仿真秒的里程计，图像/点云持续变化、时间戳无倒退，587 对双目时间戳匹配。
- 异步渲染被拒绝：启动时启用发生 USD 锁等待；延迟启用虽然时钟约 0.74 倍，但双目图像和标定停止、激光仅 2.5 Hz，不能视为有效提速。独立订阅检查确认后撤回，没有修改安装包来强开不支持的模式。
- 分离 physics-only/render-only 的诊断中曾出现 Isaac 崩溃，该诊断代码未保留。所有失败尝试保存在仓库外，未计入正式实验。
- 主线程实际 CPU 频率约 3.10 GHz，未修改服务器 governor、驱动、IOMMU、内核参数或其他人的进程。CPU/显卡 NUMA 对齐单独测试；没有证据的 CPU 绑定不作为默认配置。
- 30 项自动启动、24 项记录/任务/批次测试以及 12 个单方法选择检查通过。正式旧结果保留原始来源，继续按 `runtime_profile_id` 分组，不能混为同一运行配置的平均分。
- **仍未达到实时。** 上述增益是当前场景实测，不是所有场景的性能承诺；最终无诊断代码复测为 0.522 倍，仍非实时。旧 r6 的 5 份完成结果原样保留，新 r7 全部 336 轮使用统一最终版本重新运行，旧版本结果不混入新版本组内评分。


- 2026-11-29 性能排查（历史实现；当前 GPU 绑定与故障处理状态见 2026-12-08 条目）：`server` 的 XRDP OpenGL 为 Mesa llvmpipe，原 `droan_gl` 因 GLFW 初始化成功而把计算着色器也放到了软件 OpenGL。当时改为优先创建 NVIDIA EGL device 离屏上下文，失败时才回退桌面 GLFW 并明确报警；OpenGL 初始化标志和资源生命周期同时补齐。着色器、轨迹库与避障参数未改。实际服务日志已确认 RTX 5090；记录器新增实际规划器 renderer 和相关源码快照。此修复不能证明 Isaac 的全部计算原先都在 CPU 上，Isaac 的 RTX 渲染一直使用 GPU。
- 独立性能测试保存在仓库外。关闭 Isaac 观察窗口、保留传感器和 RViz 后，干净的 60.064 仿真秒测试用了 182.800 现实秒（约 0.329 倍实时），飞行 59.63 m，四项导航数据检查有效，退出清理通过。有观察窗口的此前短测试约 0.13–0.17 倍实时；这不是全部场景实时运行的承诺。最初 headless 测试受到 py-spy 采样干扰，不能用其整体耗时计算干净的提速成绩。
- 同一配置恢复 Isaac 观察窗口后，30.000 仿真秒用了 182.801 现实秒（约 0.164 倍实时）；无观察窗口测试约快 2 倍。额外的 Isaac 启动前 32 CPU affinity 测试为 30.032/83.200 秒，单次差异不足以证明稳定收益，相关临时代码已撤回。长队列 r6 显式使用 `--low-vram`，保留 RViz 和传感器渲染；手动脚本的默认观察窗口设置不变。前四轮旧结果保留原来源，并按运行配置分组，不混成同一性能配置的平均分。
- 双目视差进程在 512 逻辑 CPU 的服务器上创建了 525 个线程。仅设置 `OPENCV_FOR_THREADS_NUM=4` 的试验没有约束该版本 TBB 的实际 worker 池，因此已撤回。`sim.launch.xml` 改为在该节点启动前，将其 CPU affinity 限制为继承允许集合中的前 4 个 CPU；不修改宿主设置、不扩大已有 cpuset，其他节点不受影响。图像尺寸、频率和 StereoBM 参数不变；实测进程线程数降为 17，30.016 仿真秒/89.200 现实秒（约 0.337 倍实时），飞行 28.48 m、导航数据检查和清理均通过。降低了 CPU 占用，但没有证据表明它显著提高整个仿真速度。
- 2026-11-29 发现一个独立的传感器启动故障：RGB/语义建图仍工作，但右 CameraInfo 发布者为零，双目视差和局部轨迹均未产生，飞机起飞后悬停。ZED 子图改为左 render product → 右 render product → 双目 CameraInfoHelper 顺序触发，避免一次性 helper 在右产品未创建时锁定单目模式；相机分辨率、基线和算法参数未改。
- 自动起飞增加左右 CameraInfo（含有效右投影基线）和视差检查；计分还要求局部规划器已执行。记录器持续保存传感器有效性/消息年龄以及 `planner_stuck` 事件，断流记为基础设施故障，不把故障轮纳入算法成绩。之前的仅进程存活/地图存在检查不足以证明导航链路可用。该修复不加入人工航点或自动回退策略。
- 发布前检查：14 个 Python、4 个 Shell、2 个 XML 文件语法通过；现有 28 项自动启动测试和 18 项评估测试通过；构建和实验入口 dry-run 通过。测试文件保留在本机验证缓存中，此次未迁入项目。没有重新构建完整镜像或重新运行整轮仿真。
- 显存优化曾在 RTX 4080 / PyTorch 2.9.1 / CUDA 13.0 中进行 48 组数值测试和梯度检查。250000×512 体素、5 个查询的 float32 合成基准，额外分配峰值从约 5377 MiB 降到 69.6 MiB；最大概率差约 `4.53e-6`。这是算子基准，不代表完整仿真显存都减少同样比例，也不保证长时间运行不会 OOM。
- **尚未修复：卡住后的自动恢复未接通。** 当前自动启动发送 `Global Plan Commanded`，该行为树分支只跟随全局路径；`Stuck → Rewind` 在 `Autonomously Explore Commanded` 分支。已经观察到全部局部轨迹被判为碰撞/未知后长期悬停。尚未确定轨迹被拒绝的最底层原因，此次发布不改变该行为。
- 2026-11-19 14:14:54 启动的 ConstructionSite 轮次最终因 600 秒仿真预算耗尽结束，Progress 0/1；这不是成功导航验证。该轮进程在上述显存优化写入前启动，不能用它证明新算子已经通过整轮验证。

不上传本机 Docker 数据、镜像、模型缓存、编译产物、实验原始日志或凭据。仓库文件之外的驱动、Docker data-root、系统依赖和容器内手工状态不会随 Git 迁移；新机器应重新准备和构建。


## 2026-12-01: interrupted ablation runtime fixes

- Assign RayFronts, Isaac/MACVO and LVLM to separate GPUs on multi-GPU hosts; record physical UUIDs and free-memory checks. Overrides: RAVEN_RAY_GPU, RAVEN_SIM_GPU, RAVEN_LVLM_GPU (physical index or UUID). Single-GPU hosts still share memory with an explicit warning. This does not pool GPU memory or change model precision, sensor settings, navigation scores or similarity calculations.
- FrontierBehavior now retains the current waypoint when height filtering/DBSCAN yields no candidates. Normal candidate clustering, ranking and random selection are unchanged; old and new outputs were compared with identical input and seed.
- After docker stop returns, verify the same container ID is stopped with PID 0, waiting up to 90 additional seconds for a delayed containerd exit event. Never restart the Docker daemon or kill unrelated jobs.
- Keep Isaac crash dumps for investigation. The libomni.usd native crash is not yet root-caused or certified fixed. Continuous collision-only candidate sets remain review cases; no recovery/navigation algorithm was added.
- --resume-runtime-fixes explicitly permits these listed source changes while preserving old valid results with their original runtime profiles and hashes. Results from before/after these fixes must remain identifiable; prior invalid attempts remain recorded.

## 2026-12-01: retry invalid batch episodes in place

- Later update requested by the user: retries are now bounded. `MAX_ATTEMPTS = 3` / `--max-attempts 3` counts the initial attempt and prior attempts on in-place resume. Exhausted combinations are marked `skipped_retry_limit`, excluded from valid scores, and the queue continues. Valid results are always kept even if they previously took more attempts. Only a summary reason and counters remain for skipped failures; no failed telemetry directory is retained. This supersedes the unlimited policy below.

- `run_batch.py` now defaults to unlimited retries of the same scene/task/start/variant, using the identical command, seed and budgets. `--no-retry-invalid` restores the previous behavior. No navigation, model, sensor or scoring implementation changes are included.
- After the episode process exits and all four experiment containers are confirmed stopped, discard only that invalid attempt's episode directory and launcher log. Retry after 30 seconds, doubling the delay up to 300 seconds. A stop marker or interrupt still stops the queue. Source/resource changes remain a hard stop; insufficient disk space or incomplete cleanup pauses the queue without touching valid results.
- Existing validation decides validity. Valid `budget_exhausted` results remain valid even with zero/partial progress; low scores do not trigger retries. Failed trajectories are removed, while summary attempt/retry counters disclose retries. Persistent infrastructure failures can therefore keep one combination retrying indefinitely.
- `--resume-from DIR --output DIR --resume-in-place --consolidate-results` resumes the same batch, keeps valid episodes, and copies carried valid episode files into that batch without deleting their original copies. Original runtime profiles, source paths and manifest remain identifiable; different runtime profiles still have separate group statistics. Successful retries use their planned episode directories beside the other valid results.
- Updating a running batch's frozen source does not interrupt its current child. It finishes and records that episode, then refuses to launch the next with changed source. A separately arranged handoff can start the updated runner only after the previous runner exits and releases its lock.

## 2026-12-03: 独立的论文算法对比队列

新增文件只有 `run_raven_comparison.sh`。配置在文件顶部，也能用命令行覆盖；`run_batch.py` 的消融执行逻辑没有修改。对比入口只用 AST 读取其中的任务和几何检查起点，不会导入或执行它。

```bash
# 只读查看计划：默认 4 场景 × 10 任务 × 3 起点 × 4 方法 = 480 轮
bash run_raven_comparison.sh --preview

# ConstructionSite / blue tarp 的四方法、三个起点，共 12 轮
bash run_raven_comparison.sh --scenes ConstructionSite --task-types I --tasks 'blue tarp'

# 完整队列；默认脱离 SSH 会话后台运行，并打印日志和状态文件路径
bash run_raven_comparison.sh

# 只选一个方法/起点；选项可以组合
bash run_raven_comparison.sh --scenes FireAcademy --task-types II --methods vlfm3d --starts P1

# 在同一记录目录续跑，使用该批次冻结的配置；有效结果及尝试计数保留
bash run_raven_comparison.sh --resume /absolute/path/to/comparison-batch
```

- 四方法为 `raven`（Full）、`frontier3d`、`fpv-lvlm`、`vlfm3d`。RAVEN 使用全部行为和 LVLM；Frontier 仅使用几何前沿决策但共用建图编码器；FPV 运行作者 `baseline.py`；VLFM 使用作者仓库的 3D 适配。所有方法保持 MACVO、随机规划器和原局部规划器，不替换相似度、路径选择、模型提示词或传感器。只修复 VLFM shell 参数透传和 FPV 在任务尚未到达时的启动时序。
- I/II 任务复用现有论文任务表；III 按论文附录 A5 的两阶段任务，找到第一类至少一个实例才公开第二类，复用既有评估实现。仍只运行已下载的四场景。三起点是本地几何验证坐标，Isaac 6.0、1800 仿真秒、评分半径 6m、体素航点半径 5m 是本地实验条件；5m 不等于作者原版 3m。无 oracle 最优路径，PPL 留空，不宣称论文逐项完全复现。
- 默认每组合最多 3 次（含第一次），30/60 秒退避后重试，耗尽标为 `skipped_retry_limit` 并继续。成功的重试直接放回该组合固定目录。无效轨迹/原始日志在确认容器退出后删除，`summary.json` 留原因、日志尾部和尝试数。低分、零分、短航程、正常预算耗尽不触发重试。现有导航健康检查失败标为无效待复核，不能解释成算法搜索失败。
- 外部监督涵盖整个启动、仿真时钟停滞和退出清理；默认启动最多 1800 现实秒、导航阶段最多 21600 秒，仿真钟连续 180 秒不推进触发结束。先请求正常退出，再有界升级退出信号，只清理本仓库的容器 ID。Docker 无法确认退出、源码变化、磁盘不足会留下明确 `blocked` 状态，不重启宿主、Docker 或其他用户任务；不能保证整机/驱动死锁时自动恢复。
- 默认结果在 `~/nagisa/raven-experiments/comparison/comparison-时间/`。批次保留 `manifest.json`、`summary.json/csv`、`summary_by_method.json`、`batch_status.json` 和后台 `batch.log`；每有效轮仍由原记录器写实际目标坐标、轨迹、航点、状态时间线、结果和图。有效均值必须同时报告有效数量/计划数量；科研比较优先使用四方法均有效且同版本的配对组，不能隐藏耗尽重试的组合。
- `--foreground` 在终端运行；`--wait-idle` 等现有实验释放锁，不停止它；`touch <批次>/STOP_AFTER_CURRENT` 在本轮结束后停队列，`STOP_NOW` 请求立即退出。继续前移除自己创建的 STOP 文件，再 `--resume`。重复启动同一批次被目录锁拒绝。
- `run_raven_experiment.sh --explicit-config` 只使用批处理完整参数，避免单轮配置块中的消融开关或 `--restart` 污染对比。普通单轮调用行为保持不变。记录器的 `random_walk` 元数据修正为实际配置，汇总 CSV 改为原子写入且兼容迟到字段。
- 发布未修改本机原有 AirStack/RayFronts 其他未提交或未发布改动；子模块指针只包含上述两处启动修复。自动化测试和临时容器不放入实验结果或 Git 仓库。服务器上的旧消融队列未被本次发布中断或更新。


## 2026-12-07: comparison runtime stability (validation in progress)

- VLFM OOM remains unresolved. The four archived CUDA OOMs were at `closest_pts[:, mask, :]` (a 6.13–6.35-GiB copy with about 5.7–6.0 GiB free). Two implementation-only candidates avoided that copy and shortened temporary-buffer lifetimes. They passed 48 CPU/CUDA equivalence checks, but both failed native long-flight validation as the map grew. Those candidates are withdrawn from the active RAVEN submodule pin; the mapper is restored byte-for-byte to pre-attempt SHA-256 `05a9446af5b3e4a00399552f09185ca10d636058aadfa0b04fdecda15c665e6c` at RayFronts `74bfdf8`. A proposed bounded-memory implementation is pending explicit user clarification; no chunked calculation has been applied. Do not report the earlier small memory benchmarks as a completed fix.
- Supervision separates observed simulation pauses from isolated data loss. After 5 wall seconds without clock advancement, continuing telemetry reports must also confirm stopped odometry and both CameraInfo streams to establish a pause; its duration is excluded from the 60-second stream/link silence timers. Telemetry loss itself never proves a pause. A 180-wall-second frozen-clock limit and the existing 6-hour episode wall watchdog remain. The 1800-s simulation budget, goal/waypoint radii, seed and algorithm settings do not change.
- Auto-start command ACK, FCU synchronization and sequential-task publication confirmation use 15 simulation seconds; arming uses 30 simulation seconds. Independent wall watchdogs still bound these waits. A late ACK is observed, not retransmitted. Connected disarm/mode loss still fails immediately; takeoff retries remain disabled after arming/airborne evidence.
- Stationary navigation is now audit-only. Fresh sensors, FCU and planner heartbeat plus no feasible local trajectory are not proof of infrastructure failure. Such runs retain their actual score through the complete budget, even with zero displacement. The extra movement>=2m result filter was removed from both comparison and ablation runners; the acknowledged navigation start gate remains mandatory.
- Three archived attempts (001 blue tarp/RAVEN, 009 cabling winches/RAVEN, 014 biotoilet/Frontier-3D, all P1 attempt 1) were stopped after approximately 60 simulation seconds by the old stationary guard. They are supervisor-censored prefixes, not complete 1800-s algorithm results and not proven process crashes. Original evidence remains in the old diagnostics archive. Later valid results for 009/014 remain intact; independent repeats under the corrected rule avoid silently selecting only moving successors.
- Four of six archived data-timeout attempts emitted new local trajectories 3.39–6.55 seconds after the old evaluator stopped. Their trajectories also show 36–63 wall-second intervals with only about 0.03 simulation seconds advancing. Two remaining interrupted attempts do not have enough retained recovery evidence to classify as false alarms.
- Isaac native failures: eight archived startup crashes have `librtx.materialdb.plugin.so` in the fault stack. Installed build is Isaac 6.0.0-rc.59 / Kit 110.1.1. Global `syncLoads` was already true and is not a new fix. The per-material switch is ORed with those global flags in the installed binary, so that candidate was also ineffective and removed. `RAVEN_KIT_WORKERS=1` now bounds the Kit tasking pool (previous default 32) for validation. This is a concurrency workaround candidate, not a vendor root-cause fix; acceptance requires repeated native launches, actual thread-count inspection and flight. No driver, renderer quality, material assets, physics/sensor parameters or navigation modules are replaced.
- Valid originals are hash-checked and retained. The withdrawn mapper candidates no longer have a result-carry compatibility exception. Runtime profiles and censored-attempt history remain visible. STOP_AFTER_CURRENT now stops before another retry as well as before the next combination.
- Eight independent native startup checks (four Frontier-3D, two RAVEN, one FPV+LVLM, one VLFM-3D) completed their 30-s simulation budgets with clean shutdowns and no Isaac crash. `/proc` inspection confirmed one actual `carb.tasking` worker. A validation-only 75.28-wall-second SIGSTOP/SIGCONT of Isaac also recovered without a false timeout: the recorded FCU confirmation gap was 67.40 wall seconds / 1.20 active wall seconds; the run completed 30.032 simulation seconds and 27.25 m, with exactly one takeoff and one Global Plan command. These checks live under `raven-validation/runtime-20261207`, outside formal results. Stationary short checks are not claimed as successful navigation.
- The first native long validation rejected the copy-only candidate at 207.4 simulation seconds / 193.2 m: orthogonal-distance allocation needed 2.30 GiB with 2.19 GiB free. The second candidate passed larger synthetic checks but failed native P2 flight at 637.488 simulation seconds / 482.36 m: the same operation needed 3.13 GiB with 2.27 GiB free (28.21 GiB allocated tensors; only 166.58 MiB unused allocator reservation). This is active-data capacity pressure, not evidence that clearing cached memory alone will fix it. Formal comparisons remain stopped until a permitted solution passes long validation.
- A P1 validation reproduced stationary/no-safe-trajectory behavior: fresh stereo disparity (34.7% positive pixels), ten updated disparity-graph camera poses spanning the takeoff, a live global path and 1182 free candidate points, but zero complete free trajectories (others collided or crossed unknown space). This establishes working data flow, not proof that the original planner must find a route. The validation-only stress run was explicitly stopped at 150.6 simulation seconds for insufficient map-growth coverage; it is not an algorithm result. Formal stationary trials retain their full budget.
- A P2 startup probe exposed a separate launcher dependency error: AUTO waited for a path before pressing Global Plan, while the original Global Plan action enables the random-walk path producer. After several minutes of `WAIT_PLAN ... path=False`, one original Global Plan command immediately generated paths and started flight. AUTO now sends that command after confirmed takeoff and observation readiness without requiring its output first. The evaluator's original path/ACK start gate, algorithms and module switches remain unchanged. With the original mapper restored, independent P2 native checks completed automatically: RAVEN 45.024 simulation seconds / 39.78 m; VLFM 45.104 seconds / 47.38 m. Each sent exactly one takeoff and one Global Plan command, confirmed actual navigation and shut down cleanly. Both retained MACVO and random walk. These short checks validate startup ordering, not VLFM long-run memory stability.
- The 54 peripheral regression checks passed. All nine original valid result sets were hash-verified unchanged after native validation. AirStack, LVLM and RayFronts pins match the original formal batch; current changes are confined to launch/supervision/recording and this change log. The formal queue remains stopped: the user requested a detailed explanation of the proposed memory implementation, and has not approved that pending change. No new algorithm comparisons are launched on the strength of short smoke checks alone.

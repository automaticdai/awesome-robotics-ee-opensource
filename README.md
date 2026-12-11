# 机器人/嵌入式系统/人工智能开源项目列表

![](https://img.shields.io/github/stars/automaticdai/awesome-robotics-ee-opensource) ![](https://img.shields.io/github/forks/automaticdai/awesome-robotics-ee-opensource) ![](https://img.shields.io/github/license/automaticdai/awesome-robotics-ee-opensource)

- ⭐ 宽屏网页版见：[https://automaticdai.github.io/awesome-robotics-ee-opensource/](https://automaticdai.github.io/awesome-robotics-ee-opensource/)。
- 本页面收录优秀的机器人、嵌入式系统、人工智能相关的开源项目。
- 目前仅收录中文开源及华人发起的项目。
- 本列表由 云飞机器人实验室 ( [B站](https://space.bilibili.com/493264461) \| [知乎](https://www.zhihu.com/column/yfworld) \| [博客](https://yfrobotics.github.io/) \| [YouTube](https://www.youtube.com/@yfrobotics) \| [Instagram](https://www.instagram.com/yfrobotics/) ) 长期维护与更新。
- 欢迎贡献：如果你希望推荐别的项目加入该列表，可以在项目的 [GitHub](https://github.com/yfrobotics/awesome-robotics-ee-opensource) 上 [commit issue](https://github.com/yfrobotics/awesome-robotics-ee-opensource/issues) 或者 clone & pull request。


## 1. 机器人项目 | Robots

- [EmbodiedCN 具身中国](https://embodiedcn.com/) - 收录 628 款人形机器人型号、250 家厂商与 826 项配置的可溯源中文目录与参数对比平台（另提供 [法语版 Entropy Robot](https://entropyrobot.com/) 与 [西语版 LookForBot](https://lookforbot.com/)）。
**子分类**：[1.1 具身智能与VLA大模型](#11-具身智能与vla大模型) · [1.2 人形与足式机器人](#12-人形与足式机器人) · [1.3 机械臂、抓取与操作](#13-机械臂抓取与操作) · [1.4 无人机与空中机器人](#14-无人机与空中机器人) · [1.5 自动驾驶](#15-自动驾驶) · [1.6 SLAM、感知与状态估计](#16-slam感知与状态估计) · [1.7 仿真、数据集与遥操作](#17-仿真数据集与遥操作) · [1.8 SDK、工具、DIY创客与资源](#18-sdk工具diy创客与资源)

### 1.1 具身智能与VLA大模型

| 项目名称                      | 发起人/作者             | 项目地址                                                     | 项目介绍                                                     |
| ----------------------------- | ----------------------- | ------------------------------------------------------------ | ------------------------------------------------------------ |
| XR-1 VLA模型                  | 北京人形机器人创新中心  | [GitHub](https://github.com/Open-X-Humanoid/XR-1)            | 中国首个国标级VLA大模型，支持跨机器人平台操作，包含RoboMIND 2.0数据集和ArtVIP资产。 |
| DexVLA                        | 多机构联合             | [GitHub](https://github.com/juruobenruo/DexVLA)              | 基于Qwen2-VL的视觉-语言-动作模型，支持单臂、双臂和灵巧手等多种机器人形态的通用控制。 |
| ManiFoundation                | 新加坡国立大学/清华大学 | [GitHub](https://github.com/NUS-LinS-Lab/ManiFM)             | 通用机器人操作基础模型，通过接触合成实现对刚性、铰接和可变形物体的操作。 |
| RoboticsDiffusionTransformer (RDT-1B) | 清华大学          | [GitHub](https://github.com/thu-ml/RoboticsDiffusionTransformer) | 双臂机器人操控基础模型，采用扩散Transformer架构，在多种双臂操控任务上取得SOTA效果。 |
| RoboBrain 2.5                  | 智源研究院 (FlagOpen)/北京大学 | [GitHub](https://github.com/FlagOpen/RoboBrain2.5)           | 新一代具身AI基础模型，支持精确3D空间推理、深度感知坐标预测和时序建模，CVPR 2025延续工作。 |
| WholebodyVLA                   | 上海AI实验室 (OpenDriveLab) | [GitHub](https://github.com/OpenDriveLab/WholebodyVLA)        | ICLR 2026，面向人形机器人全身移动操作控制的统一潜空间VLA模型。 |
| X-VLA                          | 2toinf 等                | [GitHub](https://github.com/2toinf/X-VLA)                       | ICLR 2026，软提示Transformer跨形态VLA模型，AgiBot World挑战赛(IROS 2025)冠军。 |
| WALL-OSS具身基础模型           | 自变量机器人 (X Square Robot)  | [GitHub](https://github.com/X-Square-Robot/wall-x)          | 自变量机器人开源的WALL系列具身基础模型训练与推理框架，含WALL-OSS等VLA模型，预训练即可直接上真机执行操作。 |
| Galaxea G0 / GalaxeaVLA        | 星海图 (Galaxea AI)            | [GitHub](https://github.com/OpenGalaxea/GalaxeaVLA)         | 星海图开源的双系统VLA模型G0/G0.5系列与500+小时真实场景开放世界数据集，支持长程移动操作的预训练、微调与真机部署。 |
| GraspVLA抓取基础模型           | 银河通用 & 北京大学 (PKU-EPIC) | [GitHub](https://github.com/PKU-EPIC/GraspVLA)              | 基于十亿帧合成数据SynGrasp-1B预训练的抓取基础模型，纯仿真训练即可零样本迁移到真实世界开放词汇抓取。CoRL 2025。 |
| InternVLA-M1                   | 上海人工智能实验室 (InternRobotics) | [GitHub](https://github.com/InternRobotics/InternVLA-M1) | 空间引导的视觉-语言-动作框架，基于Qwen2.5-VL统一空间定位与动作头训练，面向通用机器人操作策略，MIT协议开源。 |
| DexGraspVLA灵巧抓取            | 灵初智能 (PsiBot) & 北京大学   | [GitHub](https://github.com/Psi-Robot/DexGraspVLA)         | 层级式灵巧抓取VLA框架，以VLM作高层规划器、扩散策略作低层控制器，杂乱场景灵巧手抓取成功率超90%。AAAI 2026 Oral。 |
| MiMo-Embodied跨具身大模型      | 小米 (Xiaomi MiMo)             | [GitHub](https://github.com/XiaomiMiMo/MiMo-Embodied)      | 小米开源的首个跨具身基础模型，统一自动驾驶与具身智能两大领域，在29项具身与驾驶基准上取得领先性能。 |
| RynnVLA-001                    | 阿里巴巴达摩院                 | [GitHub](https://github.com/alibaba-damo-academy/RynnVLA-001) | 基于视频生成模型预训练的VLA模型，利用人类第一视角视频演示提升机械臂操作能力，已开源训练代码与预训练权重。ICRA 2026。 |

### 1.2 人形与足式机器人

| 项目名称                      | 发起人/作者             | 项目地址                                                     | 项目介绍                                                     |
| ----------------------------- | ----------------------- | ------------------------------------------------------------ | ------------------------------------------------------------ |
| AgiBot X1开源人形机器人        | 智元机器人 (AgibotTech)  | [推理](https://github.com/AgibotTech/agibot_x1_infer) \| [训练](https://github.com/AgibotTech/agibot_x1_train) \| [硬件](https://github.com/AgibotTech/agibot_x1_hardware) | 智元机器人X1完整开源人形机器人项目，包含推理模块、强化学习训练代码和全套硬件设计资料。 |
| OpenLoong青龙人形机器人         | 上海人形机器人创新中心/开放原子基金会 | [GitHub](https://github.com/loongOpen) | 全栈开源人形机器人项目，包含动力学控制(MPC+WBC)、硬件设计、训练平台(Gymloong/MiniGym)和大规模技能调度框架(Brain)。 |
| Fourier N1                     | 傅利叶智能 (FFTAI)        | [GitHub](https://github.com/FFTAI)                              | 全球首个全开源人形机器人，公开全套硬件设计、BOM、装配指南和Fourier-GRX SDK，1.3米/38公斤/3.5m/s速度。 |
| EngineAI Humanoid              | EngineAI (松延动力)       | [GitHub](https://github.com/engineai-robotics/engineai_humanoid) | EngineAI双足机器人(SA01/PM01)的开源运动控制算法，采用端到端神经网络实现拟人步态。 |
| Booster Gym                    | Booster Robotics (加速进化) | [GitHub](https://github.com/BoosterRobotics)                  | Booster T1/K1人形机器人的端到端强化学习运动控制框架，含RoboCup自主踢球Demo。 |
| Unitree Qmini开源双足机器人    | 宇树科技 (Unitree)     | [GitHub](https://github.com/unitreerobotics/Qmini)             | 开源双足平台，提供全套BOM/装配指南、RoboTamer4Qmini控制框架与URDF模型。 |
| 萝博头 Roboto Origin           | 萝卜派对 (RoboParty)           | [GitHub](https://github.com/Roboparty/roboto_origin)       | 全栈开源的双足人形机器人，开放全部结构图纸、电子、训练与ROS2部署代码，零件可全部通过淘宝采购复刻。 |
| Microduck迷你双足机器人        | Pollen Robotics         | [GitHub](https://github.com/pollen-robotics/microduck)       | 基于强化学习策略运动的迷你鸭形双足机器人，开源Rust控制软件，支持行走、鸭嘴抓取、自主起身与MuJoCo仿真。 |
| OpenCat                       | Petoi                   | [GitHub](https://github.com/PetoiCamp/OpenCat)               | 开源四足机器人平台                                           |
| 小米CyberDog开源四足机器人     | 小米科技               | [GitHub](https://github.com/MiRoboticsLab/cyberdog_ros2)       | 小米CyberDog四足机器人的开源软件和硬件资料。               |
| unitree_rl_gym                | 宇树科技 (Unitree)     | [GitHub](https://github.com/unitreerobotics/unitree_rl_gym)   | 宇树科技四足/人形机器人强化学习训练框架，基于Isaac Gym。      |
| unitree_rl_lab                | 宇树科技 (Unitree)     | [IsaacLab](https://github.com/unitreerobotics/unitree_rl_lab) \| [MuJoCo](https://github.com/unitreerobotics/unitree_rl_mjlab) | 宇树科技机器人强化学习实现，分别基于Isaac Lab和MuJoCo。      |
| Humanoid-Gym                   | 多校联合 (RoboterAX等)    | [GitHub](https://github.com/roboterax/humanoid-gym)              | 基于Isaac Gym的人形机器人强化学习训练框架，支持零样本迁移至真实机器人。 |
| UFO                            | 萝卜派对 (RoboParty)     | [GitHub](https://github.com/Roboparty/UFO) | 基于mjlab的人形机器人无监督强化学习框架，支持Unitree G1和RoboParty RP1.3，以及动作跟踪、奖励与目标推理；G1策略已进行实机测试。 |
| Dreamwaq轮足机器人强化学习库   | yusongmin1 (哈尔滨工程大学) | [GitHub](https://github.com/yusongmin1/Dreamwaq)                | 面向轮足机器人的强化学习框架，复现DreamWaQ系列的CVAE隐式地形估计算法并支持视觉-本体感知融合，基于Isaac Gym训练、MuJoCo Sim2Sim验证，已在山猫M20轮足机器人实机部署，另含Go2倒立/后腿站立任务。（原始方法见KAIST的[DreamWaQ](https://arxiv.org/abs/2301.10602)，ICRA 2023；其改进版[DreamWaQ++](https://dreamwaqpp.github.io/)发表于T-RO 2026，暂未开源。） |
| DeepMimic                      | Xue Bin Peng (UC Berkeley) | [GitHub](https://github.com/xbpeng/DeepMimic)                 | 基于深度强化学习的物理角色动作模仿框架（SIGGRAPH 2018），通过参考动作跟踪奖励学习高动态技能，是后续人形机器人动作跟踪方法的奠基工作。 |
| BeyondMimic                    | UC Berkeley Hybrid Robotics | [训练](https://github.com/HybridRobotics/whole_body_tracking) \| [部署](https://github.com/HybridRobotics/motion_tracking_controller) | 人形机器人全身动作跟踪框架，基于Isaac Lab训练LAFAN1等高动态动作并零调参Sim2Real部署至Unitree G1，结合引导扩散模型实现测试时可控的多任务控制。 |
| SONIC (GEAR-SONIC)             | NVIDIA GEAR Lab         | [GitHub](https://github.com/NVlabs/GR00T-WholeBodyControl)     | 将动作跟踪规模化至1亿帧数据的人形机器人全身控制基础模型，支持遥操作、视频及VLA等多种指令接口，代码以Apache 2.0开源、模型权重发布于[Hugging Face](https://huggingface.co/nvidia/GEAR-SONIC)。 |
| SuperMimic                     | UC Berkeley (Liao等)    | [论文](https://arxiv.org/abs/2610.28480) \| [复现](https://github.com/CuboiLeo/SuperMimic-Reproduced) | 学习可微世界模型并以BPTT优化策略的人形动作跟踪方法（CoRL 2026），单GPU训练3小时即超越128 GPU训练7天的基线。官方代码暂未开源，链接为社区基于mjlab的Unitree G1复现。 |
| 宇树G1人形机器人手册           | 云飞机器人实验室        | [GitHub](https://github.com/yfrobotics/unitree-g1-handbook) \| [在线阅读](https://yfrobotics.github.io/unitree-g1-handbook/) | 面向初学者的宇树G1 (EDU版) 中文使用手册，涵盖开箱与安全、网络连接、SDK/灵巧手/ROS2/仿真开发、具身学习(数据集、VLA、SONIC)、硬件与故障排查，附可运行示例。 |

### 1.3 机械臂、抓取与操作

| 项目名称                      | 发起人/作者             | 项目地址                                                     | 项目介绍                                                     |
| ----------------------------- | ----------------------- | ------------------------------------------------------------ | ------------------------------------------------------------ |
| ManiSkill                     | haosulab (Hillbot)     | [GitHub](https://github.com/haosulab/ManiSkill)               | SAPIEN操控技能框架，GPU并行化机器人仿真器和基准测试平台。     |
| AnyGrasp                       | 上海AI实验室              | [GitHub](https://github.com/graspnet/anygrasp_sdk)               | 高效通用的6自由度抓取位姿估计算法，支持任意物体的机器人抓取检测。 |
| vlm_arm                       | 同济子豪兄 (TommyZihao) | [GitHub](https://github.com/TommyZihao/vlm_arm)              | 机械臂+大模型+多模态                                         |
| AgileX Cobot Magic             | 松灵机器人 (AgileX)       | [GitHub](https://github.com/agilexrobotics)                     | 基于Mobile ALOHA架构的开源双臂移动操作平台，含PiPER机械臂、AGV底盘和深度相机。 |
| RoboTwin双臂操作基准           | 港大/上海AI Lab/松灵 (陈天行等) | [GitHub](https://github.com/RoboTwin-Platform/RoboTwin)     | 面向双臂协作操作的可扩展数据生成器与基准平台，内置强域随机化与50+任务，支持多种主流策略基线评测。CVPR 2025 Highlight。 |

### 1.4 无人机与空中机器人

| 项目名称                      | 发起人/作者             | 项目地址                                                     | 项目介绍                                                     |
| ----------------------------- | ----------------------- | ------------------------------------------------------------ | ------------------------------------------------------------ |
| Prometheus自主无人机系统       | 阿木实验室 (amov-lab)   | [GitHub](https://github.com/amov-lab/Prometheus)               | 面向自主无人机的开源软件系统，支持目标检测、SLAM导航、编队控制等。 |
| EGO-Planner                   | 浙江大学FAST实验室      | [GitHub](https://github.com/ZJU-FAST-Lab/ego-planner)         | 高效的无人机梯度引导在线局部规划器。                         |
| XTDrone无人机仿真平台          | robin-shaun            | [GitHub](https://github.com/robin-shaun/XTDrone)               | 基于PX4、ROS和Gazebo的无人机仿真平台，支持集群仿真。        |
| 浙江大学FAST实验室无人机项目    | 浙江大学FAST实验室     | [GitHub](https://github.com/ZJU-FAST-Lab/Fast-Drone-250)       | 250mm自主无人机的硬件和软件设计。                           |
| 香港科技大学空中机器人项目      | 香港科技大学           | [GitHub](https://github.com/HKUST-Aerial-Robotics/FIESTA)      | 空中机器人在线运动规划的快速增量欧几里得距离场。           |
| 大疆Tello无人机SDK             | 大疆创新 (DJI)         | [GitHub](https://github.com/dji-sdk/Tello-Python)              | 大疆Tello系列无人机的Python SDK，支持编程控制和图像处理。  |

### 1.5 自动驾驶

| 项目名称                      | 发起人/作者             | 项目地址                                                     | 项目介绍                                                     |
| ----------------------------- | ----------------------- | ------------------------------------------------------------ | ------------------------------------------------------------ |
| Apollo自动驾驶平台             | 百度                    | [GitHub](https://github.com/ApolloAuto/apollo)               | 百度Apollo开源自动驾驶平台，国内最大的自动驾驶开源生态系统。  |
| UniAD                         | OpenDriveLab (上海AI实验室) | [GitHub](https://github.com/OpenDriveLab/UniAD)             | CVPR 2023最佳论文，面向规划的统一自动驾驶框架，整合感知、预测和规划。 |
| BEVFormer                     | 上海AI实验室/南京大学   | [GitHub](https://github.com/fundamentalvision/BEVFormer)      | ECCV 2022，基于纯相机的BEV感知框架，用于3D目标检测和语义地图分割。 |
| DiffusionDrive端到端自动驾驶   | 华中科技大学 & 地平线 (hustvl) | [GitHub](https://github.com/hustvl/DiffusionDrive)         | 面向实时端到端自动驾驶的截断扩散策略模型，NAVSIM基准达88.1 PDMS且以45 FPS实时运行，CVPR 2025 Highlight。 |
| 自动驾驶技术指南               | 云飞机器人实验室        | [GitHub](https://github.com/yfrobotics/self-driving-handbook-cn) \| [在线阅读](https://yfrobotics.github.io/self-driving-handbook-cn) | 系统介绍自动驾驶起源、技术与行业应用的中文手册，覆盖SAE分级、车辆架构、V2X、高精地图、计算平台、传感器到核心算法与工程落地。 |

### 1.6 SLAM、感知与状态估计

| 项目名称                      | 发起人/作者             | 项目地址                                                     | 项目介绍                                                     |
| ----------------------------- | ----------------------- | ------------------------------------------------------------ | ------------------------------------------------------------ |
| 视觉SLAM十四讲                | 高翔                    | [GitHub](https://github.com/gaoxiang12/slambook2)             | SLAM领域经典中文教程及配套代码，视觉SLAM入门必读。           |
| VINS-Mono                     | 香港科技大学            | [GitHub](https://github.com/HKUST-Aerial-Robotics/VINS-Mono) | 鲁棒通用的单目视觉惯性状态估计器，VIO/SLAM领域经典项目。     |
| VINS-Fusion                   | 香港科技大学            | [GitHub](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion) | 基于优化的多传感器状态估计器，支持单/双目相机+IMU融合。       |
| LIO-SAM                       | TixiaoShan             | [GitHub](https://github.com/TixiaoShan/LIO-SAM)              | 紧耦合激光惯性里程计（通过平滑和建图），被广泛引用的LiDAR SLAM方案。 |
| FAST_LIO                      | 港大MARS实验室          | [GitHub](https://github.com/hku-mars/FAST_LIO)               | 计算高效且鲁棒的LiDAR惯性里程计，港大MARS实验室代表作。      |
| Point-LIO                     | 港大MARS实验室          | [GitHub](https://github.com/hku-mars/Point-LIO)              | 高带宽激光惯性里程计，面向剧烈运动和振动场景，支持高频位姿输出与建图。 |
| LTA-OM                        | 港大MARS实验室          | [GitHub](https://github.com/hku-mars/LTAOM)                  | 激光惯性里程计与建图系统，结合回环检测、回环优化和长期关联，支持多次建图会话。 |
| FAST-LIVO2                    | 港大MARS实验室          | [GitHub](https://github.com/hku-mars/FAST-LIVO2)             | 快速、直接的LiDAR-惯性-视觉里程计，多传感器紧耦合方案。      |
| R3LIVE                        | 港大MARS实验室          | [GitHub](https://github.com/hku-mars/r3live)                 | 鲁棒、实时的RGB彩色LiDAR-惯性-视觉紧耦合状态估计与建图。    |
| 小觅双目相机系列               | 小觅智能 (MYNTAI)      | [GitHub](https://github.com/slightech/MYNT-EYE-S-SDK)          | 小觅双目相机系列，提供完整的SLAM和视觉算法解决方案。       |
| 宇树科技4D LiDAR SLAM          | 宇树科技 (Unitree)     | [GitHub](https://github.com/unitreerobotics/point_lio_unilidar) | 基于Point-LIO算法适配宇树L1 4D LiDAR的SLAM方案，仅使用点云与内置IMU。 |

### 1.7 仿真、数据集与遥操作

| 项目名称                      | 发起人/作者             | 项目地址                                                     | 项目介绍                                                     |
| ----------------------------- | ----------------------- | ------------------------------------------------------------ | ------------------------------------------------------------ |
| Genesis                        | 胡渊鸣等 (CMU)           | [GitHub](https://github.com/Genesis-Embodied-AI/Genesis)        | 面向机器人与具身AI的通用物理仿真引擎，纯Python实现，速度可达传统引擎数万倍，支持多种材料仿真。 |
| AgiBot-World                  | OpenDriveLab (上海AI实验室) | [GitHub](https://github.com/OpenDriveLab/AgiBot-World)      | IROS 2025最佳论文候选，面向可扩展和智能具身系统的大规模操控平台。 |
| EmbodiedGen生成式3D世界引擎    | 地平线机器人 (Horizon Robotics) | [GitHub](https://github.com/HorizonRobotics/EmbodiedGen) | 面向具身智能的生成式3D世界引擎，将文本、图像编译为物理合理、可直接仿真的3D资产与场景，支持Isaac/MuJoCo/SAPIEN/Genesis等。 |
| 宇树科技MuJoCo仿真             | 宇树科技 (Unitree)     | [GitHub](https://github.com/unitreerobotics/unitree_mujoco)    | 基于MuJoCo的宇树机器人仿真环境，集成unitree_sdk2，包含MJCF模型和地形生成工具。 |
| 宇树科技Isaac Lab仿真          | 宇树科技 (Unitree)     | [GitHub](https://github.com/unitreerobotics/unitree_sim_isaaclab) | 基于Isaac Lab的宇树机器人仿真环境，支持数据采集、回放和模型验证。 |
| Open-TeleVision                | 多校联合                  | [GitHub](https://github.com/OpenTeleVision/TeleVision)           | 基于VR头显的沉浸式机器人遥操作系统，操作者通过第一视角实时控制机器人双臂完成灵巧操作。 |
| 宇树科技XR遥操作               | 宇树科技 (Unitree)     | [GitHub](https://github.com/unitreerobotics/xr_teleoperate)    | 基于XR设备（Apple Vision Pro/Quest等）的H1/G1人形机器人遥操作系统，支持多种灵巧手。 |
| OpenWBT人形全身遥操作          | 银河通用 & 清华大学            | [GitHub](https://github.com/GalaxyGeneralRobotics/OpenWBT)  | 基于Apple Vision Pro的宇树G1/H1人形机器人全身遥操作系统，支持行走、下蹲、弯腰、抓取的真机与仿真控制。 |

### 1.8 SDK、工具、DIY创客与资源

| 项目名称                      | 发起人/作者             | 项目地址                                                     | 项目介绍                                                     |
| ----------------------------- | ----------------------- | ------------------------------------------------------------ | ------------------------------------------------------------ |
| 宇树科技机器人SDK2             | 宇树科技 (Unitree)     | [C++](https://github.com/unitreerobotics/unitree_sdk2) \| [Python](https://github.com/unitreerobotics/unitree_sdk2_python) | 宇树科技新一代机器人SDK，基于CycloneDDS，支持Go2/B2/H1/G1等机器人的开发与控制。 |
| 宇树科技四足机器人             | 宇树科技 (Unitree)     | [GitHub](https://github.com/unitreerobotics/unitree_ros)       | 宇树科技四足机器人Go1/Go2的ROS驱动包。                     |
| 宇树科技ROS2                   | 宇树科技 (Unitree)     | [GitHub](https://github.com/unitreerobotics/unitree_ros2)      | 宇树科技Go2/B2机器人的ROS2开发包，接口与unitree_sdk2一致。  |
| 宇树科技机器人控制教程         | 宇树科技 (Unitree)     | [GitHub](https://github.com/unitreerobotics/unitree_guide)     | 宇树科技四足机器人控制的开源教程项目，适合入门学习与参考。   |
| 超迷你机械臂机器人项目        | 稚晖君 (peng-zhihui)    | [GitHub](https://github.com/peng-zhihui/Dummy-Robot)         | 视频介绍：[【自制】我造了一台 钢 铁 侠 的 机 械 臂 ！【硬核】](https://www.bilibili.com/video/BV12341117rG) |
| MiniRover火星车               | 稚晖君 (peng-zhihui)    | [GitHub](https://github.com/peng-zhihui/MiniRover-Hardware)  | 自制火星车的开源资料。                                       |
| X-Bot智能机械臂写字机器人     | 稚晖君 (peng-zhihui)    | [GitHub](https://github.com/peng-zhihui/X-Bot)               | 基于CoreXY结构的机械臂。                                     |
| ONE-Robot独轮机器人           | 稚晖君 (peng-zhihui)    | [GitHub](https://github.com/peng-zhihui/ONE-Robot)           | 基于IMU和STM32的独轮自平衡机器人。                           |
| ElectronBot迷你桌面机器人     | 稚晖君 (peng-zhihui)    | [项目主页](https://github.com/peng-zhihui/ElectronBot)       | 非常小巧的桌面机器人。                                       |
| 解魔方机器人                  | 动力老男孩              | [项目主页](http://www.diy-robots.com/?page_id=46)            | 基于乐高的解魔方机器人。                                     |
| XLeRobot低成本双臂家用机器人   | 王高天 (Rice University)       | [GitHub](https://github.com/Vector-Wangel/XLeRobot)        | 约660美元的开源双臂移动家用机器人，兼容LeRobot生态，含3D打印硬件、仿真环境与VR/键盘/手柄遥操作，数小时可组装。 |
| 基于树莓派的目标识别与追踪    | 云飞机器人实验室        | [GitHub](https://github.com/automaticdai/rpi-object-detection) | 基于树莓派 + Web Camera的视觉追踪项目。                      |
| 基于Jetson的实时目标检测与追踪 | 云飞机器人实验室        | [GitHub](https://github.com/automaticdai/nvidia-jetson-object-detection) | 基于NVIDIA Jetson (Orin/Nano/Thor) 与PyTorch的实时目标检测与追踪项目，是树莓派目标识别项目的GPU加速版本。 |
| RoboWiki (云飞机器人中文百科) | 云飞机器人实验室        | [GitHub](https://github.com/yfrobotics/robowiki)             | 机器人领域的维基百科（公共知识编辑）。                       |
| Awesome-Robotics-Foundation-Models | robotics-survey    | [GitHub](https://github.com/robotics-survey/Awesome-Robotics-Foundation-Models) | 机器人基础模型研究论文和项目汇总，包括RT-1、RT-2、OpenVLA等。 |
| awesome-3dcv-papers-daily     | 3D视觉工坊              | [GitHub](https://github.com/qxiaofan/awesome-3dcv-papers-daily) | 主要记录计算机视觉、VSLAM、点云、结构光、机械臂抓取、三维重建、深度学习、自动驾驶等前沿paper与文章。 |

## 2. 嵌入式系统项目 | Embedded System

**子分类**：[2.1 创客作品与开源硬件](#21-创客作品与开源硬件) · [2.2 软件组件、GUI与中间件](#22-软件组件gui与中间件) · [2.3 调试工具与仪器](#23-调试工具与仪器) · [2.4 芯片原厂SDK与开发板](#24-芯片原厂sdk与开发板) · [2.5 物联网平台与连接](#25-物联网平台与连接) · [2.6 学习资源](#26-学习资源)

### 2.1 创客作品与开源硬件

| 项目名称 | 发起人/作者 | 项目地址 | 项目介绍 |
| --- | --- | --- | --- |
| PocketLCD: 带充电宝功能的便携显示器 | 稚晖君 (peng-zhihui)        | [GitHub](https://github.com/peng-zhihui/PocketLCD)           | 介绍视频：[【自制】你的下一个显示器，可能是个充电宝？？](https://www.bilibili.com/video/BV17D4y1X7AT) |
| L-ink电子墨水屏NFC智能卡片          | 稚晖君 (peng-zhihui)        | [GitHub](https://github.com/peng-zhihui/L-ink_Card)          | 为了解决个人使用IC卡时遇到的一些痛点设计的一个迷你NFC智能卡片，基于STM32L051和ST25DV。 |
| 低成本激光投射虚拟键盘的设计制作    | 陈世凯 (CSK)                |                                                              | - [低成本激光投射虚拟键盘的设计制作-上(原理和硬件)](http://www.csksoft.net/blog/post/lowcost.laserkbd_part1.html) <br />- [低成本激光投射虚拟键盘的设计制作-下(算法与实现)](http://www.csksoft.net/blog/post/lowcost.laserkbd_part2.html) |
| 自制低成本3D激光扫描测距仪          | 陈世凯 (CSK)                | [Google Code](https://code.google.com/archive/p/rp-3d-scanner/) | - [自制低成本3D激光扫描测距仪(3D激光雷达)，第一部分](http://www.csksoft.net/blog/post/lowcost_3d_laser_ranger_1.html) <br />- [自制低成本3D激光扫描测距仪(3D激光雷达)，第二部分](http://www.csksoft.net/blog/post/lowcost_3d_laser_ranger_2.html) |
| NixieClock辉光管时钟                | Blanboom                    | [GitHub](https://github.com/blanboom/NixieClock)             | 支持蓝牙 4.0 的辉光管时钟。                                  |
| 3D8光立方                           | 官微宏 (aGuegu)             | [项目主页](http://aguegu.net/?page_id=99)                    | 8 x 8 LED光立方。                                            |
| Gameduino 2/3                       | ExCamera / 云飞机器人实验室 | [Gameduino 2 (KS)](https://www.kickstarter.com/projects/2084212109/gameduino-2-this-time-its-personal?ref=discovery&term=Gameduino) \| [Gameduino 3 (KS)](https://www.kickstarter.com/projects/2084212109/gameduino-3?ref=discovery&term=Gameduino) | Gameduino是基于Arduino的图形交互和游戏扩展版。它是目前Arduino平台上性能最好的图形协处理器。它由ExCamera在Kickstarter上成功众筹。云飞实验室参与了工具链开发、中文手册 [(点击这里下载)](http://excamera.com/files/gd2book_cn.pdf) 以及中文推广。 |
| 妖姬 – 增强现实电子植物             | 云飞机器人实验室            | [GitHub](https://github.com/automaticdai/arduino-yaoji)      | 妖姬是云飞实验室在极客大赛中的48小时极限创作作品。妖姬是一款概念式的互动电子植物，采用了Arduino + Android的方案，融合了信息与物理的概念式作品。 |
| YF Smart Home                       | 云飞机器人实验室            | [GitHub](https://github.com/yfrobotics/yf-home-iot)          | 云飞智能家居项目旨在探索新的智能家居系统解决方案。           |
| 树莓派温湿度气象站                  | 云飞机器人实验室            | [GitHub](https://github.com/automaticdai/rpi-environmental-sensing) | 基于树莓派的开源温湿度气象站。                               |
| 小智 AI 聊天机器人 (xiaozhi-esp32) | 虾哥 (78) | [GitHub](https://github.com/78/xiaozhi-esp32) | 基于ESP32与MCP协议的AI语音聊天机器人固件，支持离线唤醒、流式语音对话和上百款开发板，是近年最火的中文开源硬件项目之一。 |
| xiaozhi-esp32-server | xinnan-tech | [GitHub](https://github.com/xinnan-tech/xiaozhi-esp32-server) | 小智ESP32的开源后端服务，可自建服务器接入各类ASR/LLM/TTS，并提供设备管理控制台。 |
| HoloCubic 透明显示桌面站 | 稚晖君 (peng-zhihui) | [GitHub](https://github.com/peng-zhihui/HoloCubic) | 带网络功能的伪全息透明显示桌面站，基于ESP32-PICO和分光棱镜。 |
| HoloCubic_AIO | 溜马小哥 (ClimbSnail) | [GitHub](https://github.com/ClimbSnail/HoloCubic_AIO) | HoloCubic的多功能AIO固件，集成天气时钟、相册、视频播放、桌面投屏、B站粉丝显示等应用。 |
| 瀚文 HelloWord 机械键盘 | 稚晖君 (peng-zhihui) | [GitHub](https://github.com/peng-zhihui/HelloWord-Keyboard) | 模块化的智能机械键盘，带墨水屏和FOC力反馈旋钮的多功能扩展模块。 |
| Peak 超迷你智能终端 | 稚晖君 (peng-zhihui) | [GitHub](https://github.com/peng-zhihui/Peak) | 基于ESP32和LVGL的口袋智能终端套件，集成屏幕、IMU、电池与多种传感器。 |
| Planck-Pi | 稚晖君 (peng-zhihui) | [GitHub](https://github.com/peng-zhihui/Planck-Pi) | 基于全志F1C200s的超迷你、低成本嵌入式Linux开发板。 |
| Ctrl-FOC-Lite | 稚晖君 (peng-zhihui) | [GitHub](https://github.com/peng-zhihui/Ctrl-FOC-Lite) | 基于SimpleFOC的低成本无刷电机FOC驱动板。 |
| 灯哥开源FOC控制器 | 灯哥 (ToanTech) | [GitHub](https://github.com/ToanTech/Deng-s-foc-controller) | 双路迷你无刷电机FOC驱动板，配套完整中文教程，是国内FOC入门的常用方案。 |
| X-TRACK 自行车码表 | FASTSHIFT (_VIFEXTech) | [GitHub](https://github.com/FASTSHIFT/X-TRACK) | 支持离线地图和轨迹记录的开源GPS自行车码表，其LVGL页面管理框架被大量项目借鉴。 |
| WatchX 智能手表 | FASTSHIFT (_VIFEXTech) | [GitHub](https://github.com/FASTSHIFT/WatchX) | 基于LVGL的开源智能手表。 |
| OV-Watch 智能手表 | No-Chicken | [GitHub](https://github.com/No-Chicken/OV-Watch) | 基于STM32F411、FreeRTOS和LVGL的开源智能手表，含心率、血氧、计步、海拔等功能，软硬件全开源。 |
| X-Knob 智能旋钮 | SmallPond | [GitHub](https://github.com/SmallPond/X-Knob) | 基于ESP32-S3、LVGL和无刷电机力反馈的智能旋钮，支持Surface Dial模式和MQTT智能家居控制。 |
| wukong-robot 智能音箱 | 潘伟洲 (wzpan) | [GitHub](https://github.com/wzpan/wukong-robot) | 简单、灵活的中文语音对话机器人/智能音箱项目，可运行于树莓派，支持大模型多轮对话。 |
| InkTime 墨水屏电子相框 | dai-hongtao | [GitHub](https://github.com/dai-hongtao/InkTime) | 可自托管的墨水屏电子相框，用AI为照片库按“值得回忆度”打分并每日推送。 |

### 2.2 软件组件、GUI与中间件

| 项目名称 | 发起人/作者 | 项目地址 | 项目介绍 |
| --- | --- | --- | --- |
| EasyLogger | 朱天龙 (armink) | [GitHub](https://github.com/armink/EasyLogger) | 超轻量级(ROM<1.6K, RAM<0.3K)、高性能的C/C++日志库，适合资源受限的MCU。 |
| FlashDB / EasyFlash | 朱天龙 (armink) | [FlashDB](https://github.com/armink/FlashDB) \| [EasyFlash](https://github.com/armink/EasyFlash) | 面向嵌入式的超轻量级数据库，支持KV键值与时序数据；EasyFlash为其前身，提供参数存储、IAP升级和日志存储。 |
| CmBacktrace | 朱天龙 (armink) | [GitHub](https://github.com/armink/CmBacktrace) | ARM Cortex-M系列MCU的错误追踪库，可自动诊断HardFault原因并输出函数调用栈。 |
| SFUD | 朱天龙 (armink) | [GitHub](https://github.com/armink/SFUD) | 基于JEDEC SFDP标准的串行(SPI) Flash通用驱动库。 |
| MultiButton / MultiTimer | 0x1abin | [MultiButton](https://github.com/0x1abin/MultiButton) \| [MultiTimer](https://github.com/0x1abin/MultiTimer) | 简单易用的事件驱动型按键驱动模块与软件定时器扩展模块。 |
| letter-shell | Letter (NevermindZZT) | [GitHub](https://github.com/NevermindZZT/letter-shell) | 功能强大的嵌入式shell，支持命令自动补全、快捷键、权限管理和函数直接导出为命令。 |
| CherryUSB | sakumisu (cherry-embedded) | [GitHub](https://github.com/cherry-embedded/CherryUSB) | 小而美、高性能、可移植的嵌入式USB主从协议栈，支持大量国产芯片的USB IP。 |
| PikaPython (PikaScript) | 李昂 (pikasTech) | [GitHub](https://github.com/pikasTech/PikaPython) | 仅需4KB RAM即可运行的超轻量级Python解释器，零依赖，可方便地绑定C模块。 |
| LuatOS | 合宙 (openLuat) | [GitHub](https://github.com/openLuat/LuatOS) | 面向物联网设备的嵌入式Lua引擎与运行框架，内存占用低，外设与网络组件丰富。 |
| AWTK | 周立功 (ZLG) | [GitHub](https://github.com/zlgopen/awtk) | ZLG开源的跨平台嵌入式GUI引擎(Toolkit AnyWhere)，支持从MCU到桌面的多种平台。 |
| MiniGUI | 魏永明 / 飞漫软件 | [GitHub](https://github.com/VincentWei/MiniGUI) | 诞生于1998年的老牌国产嵌入式窗口系统与GUI库，广泛用于各类智能设备。 |
| GuiLite | idea4good | [GitHub](https://github.com/idea4good/GuiLite) | 仅约4千行代码的header-only超轻量GUI库，可运行于单片机及各主流平台。 |
| oled-ui-astra | AstraThreshold (dcfsswindy) | [GitHub](https://github.com/AstraThreshold/oled-ui-astra) | 丝滑、易部署、易扩展的单色OLED菜单UI框架，基于C++。 |
| WouoUI | RQNG | [GitHub](https://github.com/RQNG/WouoUI) | 模仿稚晖君MonoUI风格的超丝滑OLED菜单UI，使用EC11旋转编码器控制。 |
| libhv | ithewei | [GitHub](https://github.com/ithewei/libhv) | 比libevent/libuv/asio更易用的C/C++跨平台网络库，支持TCP/UDP/SSL/HTTP/WebSocket/MQTT，常用于嵌入式Linux。 |
| mqttclient | 杰杰 (jiejieTop) | [GitHub](https://github.com/IoTSharp/mqttclient) | 高性能、高稳定性的跨平台MQTT客户端，基于socket API开发，可用于Linux及各类RTOS。 |
| bluetooth_stack | sj15712795029 | [GitHub](https://github.com/sj15712795029/bluetooth_stack) | 开源双模蓝牙协议栈，可运行于STM32和Linux，包含HCI、L2CAP、SDP、RFCOMM等协议及多种Profile。 |
| BabyOS | notrynohigh | [GitHub](https://github.com/notrynohigh/BabyOS) | 专为MCU项目开发提速的代码框架，集成大量功能模块和设备驱动。 |
| VSF | VSF Team | [GitHub](https://github.com/vsfteam/vsf) | Versaloon Software Framework，事件驱动、可抢占的嵌入式软件框架，提供类Linux的应用开发环境。 |
| SguanFOC | Sguan-ZhouQing | [GitHub](https://github.com/Sguan-ZhouQing/SguanFOC_Library) | 面向有感/无感PMSM电机的磁场定向控制(FOC)库，集成SVPWM及多种观测器和控制算法。 |
| XBOOT / XFEL | 蒋建军 (xboot) | [XBOOT](https://github.com/xboot/xboot) \| [XFEL](https://github.com/xboot/xfel) | XBOOT是带应用引擎的可扩展嵌入式bootloader；XFEL是全志SoC的轻量级FEL烧录调试工具，支持ARM与RISC-V芯片。 |
| TinyMaix | 矽速科技 (Sipeed) | [GitHub](https://github.com/sipeed/TinyMaix) | 面向单片机的超轻量级神经网络推理库(TinyML)，核心代码仅约400行，可在2KB RAM的MCU上运行。 |
| NNoM | Jianjia Ma (majianjia) | [GitHub](https://github.com/majianjia/nnom) | 面向微控制器的高层神经网络库，可将Keras模型一键部署到MCU。 |
| Tengine | OPEN AI LAB | [GitHub](https://github.com/OAID/Tengine) | 面向嵌入式设备的轻量级、高性能、模块化AI推理引擎。 |

### 2.3 调试工具与仪器

| 项目名称 | 发起人/作者 | 项目地址 | 项目介绍 |
| --- | --- | --- | --- |
| DSView | 梦源实验室 (DreamSourceLab) | [GitHub](https://github.com/DreamSourceLab/DSView) | 开源的多功能仪器上位机软件，支持DSLogic逻辑分析仪和DSCope示波器，内置丰富的协议解码。 |
| wireless-esp8266-dap 无线调试器 | windowsair | [GitHub](https://github.com/windowsair/wireless-esp8266-dap) | 基于ESP8266/ESP32的CMSIS-DAP兼容无线调试器，支持SWD/JTAG。 |
| nanoDAP | 妙思实验室 (wuxx) | [GitHub](https://github.com/wuxx/nanoDAP) | 小巧、低成本的开源CMSIS-DAP (DAPLink) 调试器硬件。 |
| H7-TOOL | 安富莱电子 (armfly) | [GitHub](https://github.com/armfly/H7-TOOL_STM32H7_App) | 基于STM32H7的多功能开发工具，集脱机烧录器、示波器、CMSIS-DAP、串口/CAN助手等功能于一体。 |
| Mini-DSO 迷你示波器 | CreativeLau | [GitHub](https://github.com/CreativeLau/Mini-DSO) | 用STC8A8K单片机制作的简易数字存储示波器。 |

### 2.4 芯片原厂SDK与开发板

| 项目名称 | 发起人/作者 | 项目地址 | 项目介绍 |
| --- | --- | --- | --- |
| ESP32智能家居开发板                | 乐鑫科技 (Espressif)      | [GitHub](https://github.com/espressif/esp-idf)                | ESP32系列芯片的官方开发框架和示例项目。                     |
| LicheeRV开发板项目                 | 矽递科技 (Sipeed)        | [GitHub](https://github.com/sipeed/LicheeRV-Nano-Build)       | LicheeRV-Nano的构建项目和开发工具。                         |
| MaixPy                             | 矽递科技 (Sipeed)        | [GitHub](https://github.com/sipeed/MaixPy)                    | 基于RISC-V平台的MicroPython实现，支持K210/K230等芯片上的嵌入式机器视觉与AI推理。  |
| Arduino-ESP32 | 乐鑫科技 (Espressif) | [GitHub](https://github.com/espressif/arduino-esp32) | ESP32全系列SoC的Arduino内核支持包。 |
| ESP-IoT-Solution | 乐鑫科技 (Espressif) | [GitHub](https://github.com/espressif/esp-iot-solution) | 乐鑫物联网方案库，包含大量外设驱动、电机控制、USB、显示、低功耗等组件与参考方案。 |
| ESP-ADF | 乐鑫科技 (Espressif) | [GitHub](https://github.com/espressif/esp-adf) | 乐鑫音频开发框架，用于开发智能音箱、网络收音机等多媒体应用。 |
| ESP AI组件 (ESP-SR / ESP-DL / ESP-WHO) | 乐鑫科技 (Espressif) | [ESP-SR](https://github.com/espressif/esp-sr) \| [ESP-DL](https://github.com/espressif/esp-dl) \| [ESP-WHO](https://github.com/espressif/esp-who) | 乐鑫端侧AI组件：语音唤醒与命令词识别(ESP-SR)、深度学习推理库(ESP-DL)、人脸检测与识别框架(ESP-WHO)。 |
| ESP-BOX | 乐鑫科技 (Espressif) | [GitHub](https://github.com/espressif/esp-box) | 乐鑫新一代AIoT开发平台，硬件与固件开源，支持离线语音交互与触屏。 |
| ESP-Brookesia | 乐鑫科技 (Espressif) | [GitHub](https://github.com/espressif/esp-brookesia) | 面向AIoT设备的人机交互开发框架，提供类手机的UI系统与AI智能体集成能力。 |
| ESP-Drone | 乐鑫科技 (Espressif) | [GitHub](https://github.com/espressif/esp-drone) | 基于ESP32/ESP32-S系列的迷你四轴飞行器开源方案，飞控代码移植自Crazyflie，支持Wi-Fi手机遥控。 |
| NanoKVM | 矽速科技 (Sipeed) | [GitHub](https://github.com/sipeed/NanoKVM) | 基于RISC-V的超小型、低成本IP-KVM，可远程管理服务器和工控机。 |
| MaixCDK | 矽速科技 (Sipeed) | [GitHub](https://github.com/sipeed/MaixCDK) | Sipeed Maix系列(MaixCAM等)视觉AI硬件的C/C++开发套件，与MaixPy共享底层API。 |
| iCESugar FPGA开发板 | 妙思实验室 (wuxx) | [GitHub](https://github.com/wuxx/icesugar) | 基于Lattice iCE40UP5K的开源FPGA开发板，可使用全开源工具链开发。 |
| M5Unified | 明栈科技 (M5Stack) | [GitHub](https://github.com/m5stack/M5Unified) | M5Stack全系列模块化ESP32开发套件的统一驱动库。 |
| LilyGO T-Deck / T-Watch | LilyGO | [T-Deck](https://github.com/Xinyuan-LilyGO/T-Deck) \| [T-Watch](https://github.com/Xinyuan-LilyGO/TTGO_TWatch_Library) | LilyGO的ESP32手持终端T-Deck和可编程手表T-Watch的开源硬件资料与驱动库。 |
| TuyaOpen | 涂鸦智能 (Tuya) | [GitHub](https://github.com/tuya/TuyaOpen) | 涂鸦开源的AI+IoT开发框架，支持T2/T3/T5AI、ESP32等多种芯片，可快速开发联网与AI智能体硬件。 |
| Blinker 点灯物联网 | 点灯科技 | [GitHub](https://github.com/blinker-iot/blinker-library) | 面向嵌入式硬件的物联网接入方案，支持Arduino、ESP32等平台，可对接主流智能音箱。 |
| Bouffalo SDK | 博流智能 (Bouffalo Lab) | [GitHub](https://github.com/bouffalolab/bouffalo_sdk) | 博流BL616/BL702/BL808等RISC-V无线芯片的IoT与MCU软件开发包。 |
| HPM SDK | 先楫半导体 (HPMicro) | [GitHub](https://github.com/hpmicro/hpm_sdk) | 先楫高性能RISC-V MCU系列的官方SDK，含驱动、中间件和RTOS支持。 |
| CH32V307 | 沁恒微电子 (WCH) | [GitHub](https://github.com/openwch/ch32v307) | 沁恒青稞RISC-V MCU CH32V307的SDK、硬件资料与例程。 |
| Nuclei SDK | 芯来科技 (Nuclei) | [GitHub](https://github.com/Nuclei-Software/nuclei-sdk) | 芯来RISC-V处理器的软件开发套件，支持裸机及FreeRTOS、RT-Thread、UCOSII等RTOS。 |
| Milk-V Duo SDK | Milk-V | [GitHub](https://github.com/milkv-duo/duo-buildroot-sdk) | Milk-V Duo系列超小型RISC-V Linux开发板的官方Buildroot SDK。 |
| Luckfox Pico SDK | 幸狐 (Luckfox) | [GitHub](https://github.com/LuckfoxTECH/luckfox-pico) | 基于瑞芯微RV1103/RV1106的Luckfox Pico微型Linux开发板SDK。 |
| K230 SDK | 嘉楠科技 (Canaan) | [GitHub](https://github.com/kendryte/k230_sdk) | 嘉楠勘智K230 RISC-V AIoT芯片的官方SDK。 |
| RKNN-Toolkit2 | 瑞芯微 (Rockchip) | [GitHub](https://github.com/airockchip/rknn-toolkit2) | 瑞芯微NPU的模型转换、量化与推理工具链，支持RK3588/RK3566/RV1106等平台的端侧AI部署。 |

### 2.5 物联网平台与连接

| 项目名称 | 发起人/作者 | 项目地址 | 项目介绍 |
| --- | --- | --- | --- |
| EMQX | EMQ (映云科技) | [GitHub](https://github.com/emqx/emqx) | 高可扩展、高可靠的分布式MQTT消息服务器，广泛用于IoT、工业物联网和车联网。 |
| NanoMQ | EMQ (映云科技) | [GitHub](https://github.com/nanomq/nanomq) | 面向边缘计算的超轻量级、高性能MQTT消息服务器/消息总线。 |
| eKuiper | EMQ / LF Edge | [GitHub](https://github.com/lf-edge/ekuiper) | 运行在资源受限边缘设备上的轻量级物联网数据流处理引擎，使用SQL定义规则。 |
| TDengine | 涛思数据 (TAOS Data) | [GitHub](https://github.com/taosdata/TDengine) | 专为物联网和工业互联网场景设计的高性能时序数据库。 |
| Xiaomi Home (Home Assistant集成) | 小米 (Xiaomi) | [GitHub](https://github.com/XiaoMi/ha_xiaomi_home) | 小米官方的Home Assistant集成，可在Home Assistant中接入和控制米家IoT设备。 |
| ImmortalWrt | ImmortalWrt社区 | [GitHub](https://github.com/immortalwrt/immortalwrt) | 面向中国大陆用户优化的OpenWrt分支，支持大量国产路由器及嵌入式Linux设备。 |

### 2.6 学习资源

| 项目名称 | 发起人/作者 | 项目地址 | 项目介绍 |
| --- | --- | --- | --- |
| EmbedSummary | zhengnianli | [GitHub](https://github.com/zhengnianli/EmbedSummary) | 精品嵌入式资源汇总，涵盖开源项目、工具、学习资料等。 |
| EmbeddedSoftwareLearn | 0voice | [GitHub](https://github.com/0voice/EmbeddedSoftwareLearn) | 面向中文社区的嵌入式软件开发学习路线与知识点总结，涵盖C/C++、驱动开发、RTOS、嵌入式Linux等。 |
| Embedded-Product-Collect | 杨源鑫 (Yangyuanxin) | [GitHub](https://github.com/Yangyuanxin/Embedded-Product-Collect) | 嵌入式产品级开源项目收集。 |

## 3. 处理器架构及操作系统 | Arch & OS


| 项目名称                    | 发起人/作者   | 项目地址                                             | 项目介绍                                                     |
| --------------------------- | ------------- | ---------------------------------------------------- | ------------------------------------------------------------ |
| 香山（XiangShan）开源处理器 | 中科院计算所  | [GitHub](https://github.com/OpenXiangShan/XiangShan) | 香山是一款开源的高性能 RISC-V 处理器。                       |
| RT-Thread                   | Bernard Xiong | [GitHub](https://github.com/RT-Thread/rt-thread)     | RT-Thread诞生于2006年，是一款以开源、中立、社区化发展起来的物联网操作系统。 |
| TencentOS Tiny              | 腾讯          | [GitHub](https://github.com/Tencent/TencentOS-tiny)  | 腾讯物联网终端操作系统（TencentOS tiny）是腾讯面向物联网领域开发的实时操作系统，具有低功耗，低资源占用，模块化，安全可靠等特点，可有效提升物联网终端产品开发效率。TencentOS tiny 提供精简的 RTOS 内核，内核组件可裁剪可配置，可快速移植到多种主流 MCU 及模组芯片上。而且，基于RTOS内核提供了丰富的物联网组件，内部集成主流物联网协议栈（如 CoAP/MQTT/TLS/DTLS/LoRaWAN/NB-IoT 等），可助力物联网终端设备及业务快速接入腾讯云物联网平台。 |
| AimRT | AimRT | [GitHub](https://github.com/AimRT/AimRT) | AimRT 是一个面向现代机器人领域的运行时开发框架。 它基于 Modern C++ 开发，轻量且易于部署，在资源管控、异步编程、部署配置等方面具有更现代的设计。AimRT 致力于整合机器人端侧、边缘端、云端等各种部署场景的研发。 它服务于现代基于人工智能和云的机器人应用，提供完善的调试和性能分析工具链，以及良好的可观测性支持。AimRT 还提供了全面的插件开发接口，具有高度可扩展性。 它与 ROS2、HTTP、Grpc 等传统机器人生态系统或云服务生态系统兼容，并支持对现有系统的逐步升级。|
| OpenHarmony | 华为/开放原子基金会 | [Gitee](https://gitee.com/openharmony) | 面向全场景智能终端的开源分布式操作系统，支持从嵌入式设备到手机等多种形态，已广泛应用于IoT和机器人产品。 |
| openvela | 小米 (Xiaomi) | [GitHub](https://github.com/open-vela/docs) | 小米基于Apache NuttX打造的开源嵌入式物联网操作系统(Xiaomi Vela)，面向可穿戴、智能家居等AIoT设备。 |
| AliOS Things | 阿里巴巴 | [GitHub](https://github.com/alibaba/AliOS-Things) | 阿里面向IoT领域的高可伸缩物联网操作系统。 |
| Huawei LiteOS | 华为 | [GitHub](https://github.com/LiteOS/LiteOS) | 华为面向物联网的轻量级实时操作系统内核，也是OpenHarmony轻量系统内核的前身。 |
| rCore-Tutorial | 清华大学 (rCore-OS) | [GitHub](https://github.com/rcore-os/rCore-Tutorial-v3) | 用Rust从零开始编写可运行于RISC-V的操作系统的开源教程。 |
| RustSBI | 洛佳 (RustSBI团队) | [GitHub](https://github.com/rustsbi/rustsbi) | Rust语言实现的RISC-V SBI固件库，已被多款国产RISC-V开发板采用。 |
| 星绽 (Asterinas) | 蚂蚁集团等 | [GitHub](https://github.com/asterinas/asterinas) | 使用Rust编写、兼容Linux ABI的内存安全操作系统内核，采用框内核(framekernel)架构。 |
| DragonOS | DragonOS社区 | [GitHub](https://github.com/DragonOS-Community/DragonOS) | 使用Rust从零自主研发、兼容Linux的开源操作系统。 |
| hvisor | 矽望社区 (syswonder) | [GitHub](https://github.com/syswonder/hvisor) | Rust编写的轻量级Type-1虚拟机监视器，面向边缘和嵌入式设备。 |
| 蜂鸟E203 | 芯来科技 (Nuclei) | [GitHub](https://github.com/riscv-mcu/e203_hbirdv2) | 超低功耗开源RISC-V处理器核及配套SoC，是国内最知名的RISC-V入门处理器之一。 |
| 玄铁OpenC910 / 无剑100 | 平头哥 (T-Head) | [OpenC910](https://github.com/XUANTIE-RV/openc910) \| [无剑100](https://github.com/XUANTIE-RV/wujian100_open) | 平头哥开源的玄铁C910高性能RISC-V处理器核，以及无剑100 MCU SoC平台。 |
| 果壳 (NutShell) | 中国科学院大学 | [GitHub](https://github.com/OSCPU/NutShell) | 国科大本科生设计的RISC-V处理器SoC，“一生一芯”计划的首期成果。 |
| tinyriscv | liangkangnan | [GitHub](https://github.com/liangkangnan/tinyriscv) | 从零开始编写的极简、易懂的RISC-V处理器核，适合学习入门。 |

## 4. 机器学习项目 | ML

| 项目名称     | 发起人/作者           | 项目地址                                                     | 项目介绍                                                     |
| ------------ | --------------------- | ------------------------------------------------------------ | ------------------------------------------------------------ |
| UnifoLM世界模型                | 宇树科技 (Unitree)     | [GitHub](https://github.com/unitreerobotics/unifolm-world-model-action) | 宇树科技开源的世界模型-动作架构(UnifoLM-WMA)，支持跨多种机器人形态的通用学习。 |
| UnifoLM VLA                    | 宇树科技 (Unitree)     | [GitHub](https://github.com/unitreerobotics/unifolm-vla)      | 面向通用人形机器人操作的视觉-语言-动作大模型(UnifoLM-VLA)。  |
| unitree_IL_lerobot             | 宇树科技 (Unitree)     | [GitHub](https://github.com/unitreerobotics/unitree_IL_lerobot) | 基于LeRobot框架的模仿学习工具，用于G1双臂灵巧手数据的训练与测试。 |
| DeepSeek     | DeepSeek-AI           | [DeepSeek-V3](https://github.com/deepseek-ai/DeepSeek-V3) \| [DeepSeek-R1](https://github.com/deepseek-ai/DeepSeek-R1) | DeepSeek 模型是近年来在自然语言处理（NLP）领域备受瞩目的开源大规模语言模型系列。其最新版本 DeepSeek-V3 采用了混合专家（Mixture-of-Experts，MoE）架构，拥有 6710 亿个参数，每个词元（token）激活 370 亿个参数。该模型在多项基准测试中表现出色，性能媲美 GPT-4 和 Claude 等领先的闭源模型。 |
| PaddleOCR    | 百度                  | [GitHub](https://github.com/PaddlePaddle/PaddleOCR)          | 支持100+语言的OCR工具包，提供文字检测、识别、版面分析等全流程能力，是GitHub上最受欢迎的中国AI项目之一。 |
| ncnn         | 腾讯                  | [GitHub](https://github.com/Tencent/ncnn)                    | 高性能神经网络推理框架，针对移动端和嵌入式设备优化，广泛应用于机器人端侧AI推理。 |
| MNN          | 阿里巴巴              | [GitHub](https://github.com/alibaba/MNN)                     | 轻量级深度学习推理引擎，支持多种硬件后端，适用于移动端和边缘设备部署。 |
| MiniCPM-o    | 面壁智能 (OpenBMB)    | [GitHub](https://github.com/OpenBMB/MiniCPM-o)               | Gemini 2.5 Flash级别的多模态语言模型，支持视觉、语音和全双工多模态直播，可在手机端运行。 |
| YOLOX        | 旷视科技 (Megvii)     | [GitHub](https://github.com/Megvii-BaseDetection/YOLOX)      | 旷视科技开源的高性能无锚点YOLO目标检测器。                   |
| InternVL     | 上海AI实验室          | [GitHub](https://github.com/OpenGVLab/InternVL)              | 开源多模态视觉-语言模型，对标GPT-4o，支持图像理解和多模态推理。 |
| Yi           | 零一万物 (01.AI)      | [GitHub](https://github.com/01-ai/Yi)                        | 零一万物开源大语言模型系列，从头训练，支持中英双语。          |
| CogVLM2      | 智谱AI                | [GitHub](https://github.com/THUDM/CogVLM2)                   | GPT4V级别的开源多模态视觉语言模型。                          |
| Step1X-Edit  | 阶跃星辰 (StepFun)    | [GitHub](https://github.com/stepfun-ai/Step1X-Edit)          | SOTA开源图像编辑模型，性能对标GPT-4o和Gemini 2 Flash。       |
| TVM          | 陈天奇                | [GitHub](https://github.com/apache/tvm)                      | *Apache TVM* 是一个用于CPU、GPU 和机器学习加速器的开源机器学习编译器框架，旨在让机器学习工程师能够在任何硬件后端上高效地优化和运行计算。 |
| MxNet        | 李沐 (Mu Li)          | [GitHub](https://github.com/apache/incubator-mxnet)          | 深度学习编程框架，支持C++/Python/R。                         |
| Caffe2       | 贾扬清 (Yangqing Jia) | [GitHub](https://github.com/facebookarchive/caffe2)          | 深度学习编程框架，支持C++/Python/Matlab。现已与Pytorch合并。 |
| PaddlePaddle | 百度                  | [GitHub](https://github.com/PaddlePaddle/Paddle)             | 飞桨（PaddlePaddle）以百度多年的深度学习技术研究和业务应用为基础，集深度学习核心训练和推理框架、基础模型库、端到端开发套件、丰富的工具组件于一体，是中国首个自主研发、功能丰富、开源开放的产业级深度学习平台。 |
| DeepVision   | 稚晖君 (peng-zhihui)  | [GitHub](https://github.com/peng-zhihui/DeepVision)          | 本项目实现了移动端CV算法快速验证框架，旨在提供一套通用的CV算法验证框架。框架经过本人一年多的开发和维护，目前已经完成绝大部分API的开发，实现包括实时视频流模块、单帧图像处理模块、3D场景模块、云端推理模块等众多功能。 |
| MMDetection  | 商汤科技              | [GitHub](https://github.com/open-mmlab/mmdetection)          | 商汤的目标检测工具箱及基准测试                               |
| ChatGLM      | 智谱AI                | [GitHub](https://github.com/THUDM/ChatGLM-6B)                | 开源双语对话语言模型，支持中英文对话。                       |
| Qwen         | 阿里云                | [GitHub](https://github.com/QwenLM/Qwen)                     | 阿里云通义千问大语言模型系列。                               |
| Baichuan     | 百川智能              | [GitHub](https://github.com/baichuan-inc/Baichuan2)          | 百川智能开源大语言模型。                                     |
| InternLM     | 上海AI实验室          | [GitHub](https://github.com/InternLM/InternLM)               | 上海AI实验室开源的大语言模型。                               |
| Qwen2-VL     | 阿里云                | [GitHub](https://github.com/QwenLM/Qwen2-VL)                 | 阿里云通义千问多模态视觉-语言模型，广泛应用于VLA模型开发。   |
| Wan2.1       | 阿里巴巴              | [GitHub](https://github.com/Wan-Video/Wan2.1)                 | 阿里巴巴开源的高质量视频生成大模型，支持文生视频，性能对标商业顶级模型。            |
| HunyuanVideo | 腾讯                  | [GitHub](https://github.com/Tencent-Hunyuan/HunyuanVideo)     | 腾讯开源的高分辨率视频生成模型，支持文生视频和图生视频，视频质量业界领先。          |
| ControlNet   | 张吕敏 (Lvmin Zhang)  | [GitHub](https://github.com/lllyasviel/ControlNet)            | 为扩散模型添加条件控制的神经网络结构，支持姿态、深度、边缘等多种控制信号，极具影响力。 |
| AnimateDiff  | 郭宇威等              | [GitHub](https://github.com/guoyww/AnimateDiff)               | 即插即用的视频动画模块，无需额外训练即可将现有图像扩散模型转化为视频生成器。        |
| CogVideoX    | 智谱AI/清华大学        | [GitHub](https://github.com/THUDM/CogVideo)                   | 开源视频生成大模型，生成质量优秀，支持文生视频和图生视频。                        |
| Janus        | DeepSeek              | [GitHub](https://github.com/deepseek-ai/Janus)                | 统一多模态理解与生成的框架，通过解耦视觉编码解决理解与生成任务之间的冲突。          |
| GroundingDINO | IDEA Research        | [GitHub](https://github.com/IDEA-Research/GroundingDINO)      | 开放集目标检测框架，通过自然语言描述实现任意类别目标的定位，零样本检测能力强。       |
| FunASR       | 阿里达摩院            | [GitHub](https://github.com/modelscope/FunASR)                | 工业级端到端语音识别工具链，支持语音识别、标点恢复、说话人分离等任务。              |
| ChatTTS      | 2noise                | [GitHub](https://github.com/2noise/ChatTTS)                   | 专为对话设计的高质量中英文语音合成模型，支持细粒度韵律控制（停顿、笑声等）。        |
| Kimi K2      | 月之暗面 (Moonshot AI) | [GitHub](https://github.com/MoonshotAI/Kimi-K2)               | 1万亿参数MoE开源大模型(激活32B)，在SWE-Bench Pro等编码与智能体任务上对标GPT-5.5，含K2 Thinking推理版本。 |
| MiniMax-M2   | MiniMax (稀宇科技)     | [GitHub](https://github.com/MiniMax-AI/MiniMax-M2)            | 230B参数MoE模型(激活10B)，MIT许可，Artificial Analysis智能指数开源模型全球第一，专为编码与智能体工具调用优化。 |
| GLM-4.6V     | 智谱AI (Z.ai)         | [GitHub](https://github.com/zai-org/GLM-V)                    | 多模态视觉推理大模型，支持思维链推理与可扩展强化学习，含106B-A12B云端版与9B-Flash端侧版。 |
| Hunyuan3D-2.1 | 腾讯混元               | [GitHub](https://github.com/Tencent-Hunyuan/Hunyuan3D-2.1)    | 首个生产级开源3D资产生成模型，支持图像到高保真3D+PBR材质，含完整训练代码与权重。 |
| HunyuanWorld | 腾讯混元               | [GitHub](https://github.com/Tencent-Hunyuan/HunyuanWorld-1.0) | 首个开源、可仿真、沉浸式3D世界生成模型，从文本或图像生成可交互的3D场景。 |

---

**其他优秀项目更多项目持续收集中... 欢迎在issue中投稿!**

---

本项目由 [云飞机器人实验室](https://yfrobotics.github.io/) 长期维护与更新。最后更新时间： 2026年12月1日

## Star History

[![Star History Chart](https://api.star-history.com/svg?repos=automaticdai/awesome-robotics-ee-opensource&type=date&legend=top-left)](https://www.star-history.com/#automaticdai/awesome-robotics-ee-opensource&type=date&legend=top-left)

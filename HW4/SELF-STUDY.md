# HW4 公开自学实现

以本目录原始 `lab4.pdf`（到期日 2022-01-17）及 `wave.unitypackage` 为准。独立编写 `Scripts/wave_motion.cs`，不使用社区答案。`validation/prepare_hw4_assets.py` 只替换原包的 wave_motion 脚本，保留场景、GUID、材质及两个拖动脚本；检查原始 100×100 网格、rate=0.005、damping=0.996、gamma=0.004、每帧八次更新和三个 CG 方法未更改。

必做部分完成高度读写、守恒水滴、零法向导数边界、两方块接触面及 masked Poisson 压力修正。每步清空 mask 外压力和 CG 搜索方向，避免方块移动后旧搜索方向通过 Laplacian 污染新解。两个方块合并求解；投影重叠处采用最低底面一次，未接触水面的列不施压。包围盒限定候选网格，以从盒底下方向上发出的单个 Collider.Raycast 求真实底面，支持旋转。与生产 API 对照见 [Collider.Raycast](https://docs.unity3d.com/2021.3/Documentation/ScriptReference/Collider.Raycast.html) 和 [Physics.SyncTransforms](https://docs.unity3d.com/2021.3/Documentation/ScriptReference/Physics.SyncTransforms.html)。

`twoWayCoupling` 默认关闭，保持原场景拖动行为；在 Inspector 打开后启用 bonus 的压力合力、力矩、重力、世界空间惯性张量和四元数刚体积分。按每格面积 0.01 将 gamma 缩减后的虚拟高度转换为向上力，比例系数 1；两方块质量各 0.2，子步 dt=0.004，速度阻尼 0.999、角速度阻尼 0.99。这些是本实现选择，讲义没有指定这些单位和数值，不声称经物理标定。拖动中的方块保留手动位姿并清零速度，另一方块仍参与耦合。

本模型是高度场与竖直虚拟压力近似，不实现流体体积网格、完整浸没浮力、水平流体阻力或方块间碰撞。假定原水面世界变换为单位变换，方块具有原拖动组件和非退化 BoxCollider。整池全部被接触 mask 覆盖时的纯 Neumann 奇异问题不在原两小方块场景范围内。

两项 Neumann Laplacian 的全局和均为零，故总高度满足 S_new=S+damping*(S-S_old)。波动差分采用 double 中间运算；每步写回 float 前按该零频率恒等式补偿舍入误差，均匀分配后将再量化的残差放入绝对高度最小的列。不将水量强行重置为零，也不消除真实的初始平均速度。记录最大单列修正，并独立检查非零平均速度的衰减。此前只增加中间精度仍未通过水量漂移检查，保留该失败，不放宽水量阈值。

所有 C# 编译与模拟只在分支 `edidada/games103-labs` 的 `hw4.yml` Actions 中运行。数值程序直接编译生产脚本及原拖动组件，使用明确隔离的数学/解析盒几何适配器；不执行拖动脚本的相机/鼠标路径。小规模独立解析与稠密求解对照之外，运行四组原始 100×100 网格各 360 帧（2880 子步）：自由波、原静止双方块、脚本平移/旋转双方块、bonus 双向动力学。保留所有逐帧 CSV、末态高度和位姿、误差及不利观测。数值完整性阈值是自检，不冒充课程 grader。

数值适配器不执行 Unity 引擎、PhysX、渲染或真实鼠标输入，随机序列是 System.Random，不能推断 Unity 随机流一致。交付包的真实 Unity 导入、播放、交互和视觉验收仍待完成，正式 SmartChair 提交未做。

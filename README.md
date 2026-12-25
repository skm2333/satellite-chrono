# 机器人卫星碰撞与缓冲 · Chrono 机构仿真

本工程按[已采用的技术路线](../docs/Chrono物理仿真_可行性讨论总结.md)建立独立的 Chrono 机构模型。已完成基础一致性试验、双星直接碰撞、两级缓冲、捕获切换、界面拉伸与并联固定装置验证。Chrono 主仿真直接调用 PyChrono，独立求解。

**[查看捕获时刻对照曲线](results/timing/index.html)**　·　[因素分析报告](捕获时刻提前_因素分析.md)　·　[逐项时间差](results/timing/effects.csv)

中心正碰时，Chrono 在初触后 2.513 ms 捕获，Python v3.5 在初触后 217.029 ms 捕获。两者沿用同一判据。Chrono 接触头先于本体回弹，足端法向速度提前由负转正。对照试验分别改变运动件质量、接触阻尼及限位处理，另用无惯性模型交叉核验。

在本目录运行 `.\运行捕获时刻分析.ps1` 可复算。脚本使用本工程的 `.conda` 运行 Chrono，再使用 `../satellite-collision-simulator/.venv` 独立复算 v3.5。分析结果写入 `results/timing`，保留原有缓冲与捕获结果。

**[打开捕获与连接三维回放](results/capture/index.html)**　·　[验证报告](捕获与固定验证.md)　·　[工况汇总](results/capture/metrics.csv)　·　[检查表](results/capture/checks.csv)

## 捕获与并联固定

直接用浏览器打开离线回放。建议在“中心捕获”中选择“初触 60 ms”，依次查看捕获、拉力峰值、最大拉伸、垫锁止和完全接入。固定装置的示意连线为了显示清楚做了偏置。切换到“仅黏附”“仅固定”“关闭捕获”可以分辨两条传力路径。低切速和超门限试验用于检验过零判据，暂未加入切向摩擦。

在本目录运行以下命令，将使用工程内的 PyChrono 环境和最多四个工作进程重新计算 13 组试验，执行检查并更新 `results/capture` 下的同名文件。已有结果可直接查看。

```powershell
.\运行捕获验证.ps1
```

- [capture_model.py](capture_model.py) 处理法向速度过零、界面拉伸、回程过渡和三向连接力。[capture_motion.py](capture_motion.py) 记录时程、事件、动量及能量收支。
- [capture_run.py](capture_run.py) 组织工况并调用[检查程序](capture_verify.py)与[回放生成器](capture_publish.py)。[回放模板](capture_replay.html)复用前一阶段的相机与显示几何。
- [事件表](results/capture/events.csv)中的 `open` 指界面张开，捕获后仍能传拉力。完全接入仅表示固定装置的接入权重达到一。中心工况在锁止缓冲垫之前就发生了首次局部回弹和捕获，详见[跨模型对照](捕获与固定验证.md)。

## 前阶段基线

**[打开两级缓冲三维回放](results/buffer/index.html)**　·　[两级缓冲验证报告](两级缓冲验证.md)　·　[工况结果](results/buffer/metrics.csv)

## 两星外观与计算几何

[双星全景](双星全景.png) · [机器人卫星外观](机器人卫星外观.png) · [两级机构](缓冲特写.png) · [叠加碰撞几何](等效碰撞球.png)

![蓝色圆盘机器人卫星，外罩闭合](机器人卫星外观.png)

三套回放共用[星体显示几何](geometry.py)和[三维绘制代码](satellites.js)。外观参考旧版《0-碰撞附着动力学建模(1)》图 1-1、图 1-3。机器人卫星采用蓝色分层圆盘与后部深色模块，不带展开式太阳翼。目标星为金色舱体，两侧各有一组分段太阳翼。外壳细节和足端形状为示意，尺寸未经实物核定。由仿真时程决定相对位置，未按插图调整两星间距。

- “机器人外观”显示完整外罩。“机构视角”和“缓冲特写”隐藏前罩，后者默认采用正投影侧视。拖动可旋转，点击当前视角可还原。
- “零件标注”显示随模型移动的引线。“等效碰撞球”显示 Chrono 接触检测使用的球面，默认关闭。球半径 50 mm，球顶与图示足端前沿在中心正碰方向重合。未启用圆盘面接触。
- [缓冲特写图](缓冲特写.png)和[等效球叠加图](等效碰撞球.png)取自同一触限时刻。机构行程、垫压缩量和界面压入量分别记为 $s$、$q$ 和 $\delta$。

## 两级缓冲机构与行程限位

在本目录运行下列脚本，使用工程自带的独立 Conda 环境，重新计算 24 组试验并更新 `results/buffer` 下同名文件。已有回放可直接离线打开。初次查看建议选择“高速触限”与“缓冲特写”，依次观察垫锁止、机构触限、止挡释放和末态。切回“基准正碰”并与“关闭垫锁止”比较末态，可检查永久压缩。

```powershell
.\运行缓冲验证.ps1
```

- [buffer_model.py](buffer_model.py) 设置四刚体、两级移动副、弹簧阻尼和不可逆压缩约束。内部件质量暂按 0.20 kg 与 0.10 kg 建模，初始整机惯量按平行轴定理配平。
- [buffer_motion.py](buffer_motion.py) 负责事件、时程、受力和能量记录。[buffer_verify.py](buffer_verify.py) 设置工况与步长、验证并生成 [回放](results/buffer/index.html)。[buffer_replay.html](buffer_replay.html) 是模板。三维页面使用本地 Three.js 0.160.1，见 [MIT 许可](vendor/LICENSE)。
- [事件表](results/buffer/events.csv) 区分间隙过零与原生力启停。[检查表](results/buffer/checks.csv) 记录逐项判据。[运行参数](results/buffer/summary.json) 记录版本与质量分配。该基线关闭捕获，缓冲垫触顶锁止与两星黏附分别判断。

## 双星直接碰撞基线

**[打开双星三维回放](results/impact/index.html)**　·　[动态阻尼验证说明](动态阻尼验证.md)　·　[四项基础验证](results/report.html)

## 双星碰撞与回放

直接用支持 WebGL 的浏览器打开回放。选择速度和阻尼模式，点击“播放”。可在双星全景、接近视角和接触特写间切换，拖动旋转、滚轮缩放。点击事件按钮或曲线定位时刻，左右箭头逐采样点检查。默认 0.05 倍速。回放页内嵌三维模型、时程和 Three.js，不需要联网。下载链接需要保留同目录 CSV。

在本目录用 PowerShell 重新计算 18 组工况并生成回放

```powershell
.\运行碰撞.ps1
```

- [geometry.py](geometry.py) 定义两星共享的显示部件、质量、惯量和单独的碰撞形状。[impact.py](impact.py) 负责推进、事件测量、标定和独立参考积分。
- [collision.py](collision.py) 生成 [18 组指标](results/impact/metrics.csv)、[阻尼对比](results/impact/comparison.csv)、[逐项检查](results/impact/checks.csv)、[版本与设置](results/impact/summary.json)及回放。重新运行会更新 `results/impact` 同名文件。
- [replay.html](replay.html) 是生成模板，实际打开 `results/impact/index.html`。渲染库为 Three.js 0.160.1，见 [MIT 许可](vendor/LICENSE)。渲染只读取仿真生成的两星位姿，不参与力学计算。

## 本机复跑基础验证

在本目录的 PowerShell 中执行

```powershell
.\运行验证.ps1
```

脚本调用本目录 `.conda` 中的解释器，临时设置库路径，退出时恢复原环境。每次运行会更新 `results` 下同名文件。若任一数值检查未通过，脚本会报告失败。可直接打开[离线报告](results/report.html)，不需要启动服务器。

## 在另一台 Windows x64 电脑上重建

需要 Conda。仅在新目录中首次安装时运行下列命令，已存在且可用的环境无需重建。

```powershell
conda create --prefix .\.conda --file .\conda-win-64.lock -y
.\运行验证.ps1
```

[精确依赖清单](conda-win-64.lock)固定本次安装的构建和包地址。[environment.yml](environment.yml)记录直接依赖，若需重新求解间接依赖可改用 `conda env create --prefix .\.conda --file environment.yml`。PyChrono 的 Windows 包附带多种模块的依赖，首次下载约 2 GB，应另留解压空间。这四项测试使用 CPU。建议把源代码和结果文件复制到新目录后重建环境，不要直接移动 Conda 安装目录。

## 算例和物理假设

采用 SI 单位、零重力、SMC 系统、Bullet 碰撞检测、线性化隐式 Euler 积分。弹簧算例设固定基座，压入算例设固定盒面，其余刚体自由运动。[参数参考](../satellite-collision-simulator/docs/v3.5-参数表.md)为 `20261209-eq37-v2`。以下单元试验中单独选定的质量、尺寸和载荷只用于检查接口和物理规律。

| 试验 | 输入和理论对照 | 数据 |
| --- | --- | --- |
| A1 自由运动 | 10 kg 机器人从 −1.9 m 以 −0.10 m/s 沿 X 轴远离静止的 1000 kg 目标星。两侧均开启碰撞检测，初始表面间隙 50 mm。10 s 末机器人应位于 −2.9 m | [轨迹](results/free_motion.csv) |
| 已知力与力矩 | 初始静止，沿 +X 施加 2.6 N，分别在质心和 +Y 偏移 50 mm 处取样。预期平动加速度 0.26 m/s²，偏心力矩 −0.13 N·m，绕 Z 轴角加速度 −1 rad/s² | [两种力臂](results/known_forces.csv) |
| 单级弹簧阻尼 | 2 kg 滑块通过移动副和 `ChLinkTSDA` 与固定基座相连。刚度 100 N/m，阻尼 20 N·s/m，原长 0.1 m，初始伸长 10 mm，由静止释放。比较 2、1、0.5 ms 三档步长，时长 1.6 s | [时程](results/spring_damper.csv) · [收敛性](results/convergence.csv) |
| Hertz 弹性压入 | 半径 50 mm 的球与盒面，留 1 mm 间隙及压入 0.1、0.5、1 mm。每个深度重新建模，零速度取样，不推进时间。用接触回调读取检测深度、有效半径及接触坐标系下的力，另查刚体所受世界系合力 | [接触记录](results/hertz.csv) |

滑块相对弹簧原长的位移为 $x$，解析结果为

$$
x(t)=0.01e^{-5t}(\cos 5t+\sin 5t),\qquad v(t)=-0.1e^{-5t}\sin 5t .
$$

压入试验中两侧材料取相同的杨氏模量和泊松比，$\nu=0.30$。由 $E^*=E/[2(1-\nu^2)]$ 与 $(4/3)E^*\sqrt{R}=2.0\times 10^6\ \mathrm{N/m^{1.5}}$ 反算材料参数。显式设置后端缺省有效半径，并核对回调实际报告的值，试验后恢复原值。力误差分别按指令压入量和检测压入量计算，以区分几何误差和接触力计算误差。弹性压入算例不检验动态阻尼。

## 检查与适用范围

- [cases.py](cases.py) 建立和求解各个小系统。[validate.py](validate.py) 计算误差、执行检查并导出数据。[report.py](report.py) 生成离线图表。
- [逐项检查](results/checks.csv)列出误差、单位、上限与是否通过。[运行记录](results/summary.json)保存构建号、积分方法、步长对照和各项检查。每项判据为本阶段的数值回归标准，不能当作实物验收标准。
- 第四阶段已验证捕获、拉伸和并联连接。切向摩擦、拉脱和失效判据尚未接入。参数优化与独立检验留在现有 Python 程序中。

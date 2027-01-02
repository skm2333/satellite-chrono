# 配置 A · 两星碰撞与连接的 Chrono 独立验证

**[工程交接](工程交接.md)**　·　[八工况完整合集（1 分 52 秒）](results/config_a/phase6/media/all_cases.mp4)　·　[独立视频与高清静帧](results/config_a/phase6/media)

配置 A 已完成六阶段验证。第六阶段包含 8 段独立视频、2 个合集、74 张静帧和 4 组论文图表。A2 关闭捕获后分离，A3、A4 捕获并达稳，A5、A6、B4、B5 已捕获但 10 s 内未达稳。B6（D1 第 22 组，+10°）拒绝捕获后分离。[三档复核与历史归档](B6失捕与分离.md)。

**斜碰工况已修订。** [改前改后对比](斜碰工况修订.md) · [A5、B4 初触与几何修订 CSV](results/config_a/phase6/oblique_revision.csv)。在第四、第五阶段 JSON 的 `robot_yaw_deg` 中指定机器人绕 +Z 的有符号偏航角，速度向量取模后沿旋转后的本体 +X 方向。程序按初触点反推初始质心。目标星前壁固定。Python 对照使用本工程独立导出的同初值算例，Python 仿真器已另行同步典型工况，论文旧批次仍采用原定义。

**[打开论文与答辩素材总览](results/config_a/phase6/report.html)**　·　**[第六阶段 · 前五阶段验证汇总](第六阶段验证汇总.md)**　·　[八工况交互回放](results/config_a/phase6/index.html)　·　[42 秒答辩视频](results/config_a/phase6/media/defense.mp4)　·　[论文图表和讲解](答辩素材说明.md)　·　[工况简表](results/config_a/phase6/outcomes.csv)

**[打开 B4、B5、B6 捕获判定回放](results/config_a/phase5/index.html)**　·　[第五阶段验证报告](第五阶段验证.md)　·　[过零及捕获时差](results/config_a/phase5/event_timing.csv)　·　[临界扰动与再接触](results/config_a/phase5/boundary.csv)　·　[检查表](results/config_a/phase5/checks.csv)

**[打开 A4 与 A5 三维回放](results/config_a/phase4/index.html)**　·　[第四阶段验证报告](第四阶段验证.md)　·　[捕获时差](results/config_a/phase4/capture_timing.csv)　·　[指标对照](results/config_a/phase4/comparison.csv)　·　[检查表](results/config_a/phase4/checks.csv)

**[打开 A3 与 A6 捕获回放](results/config_a/phase3/index.html)**　·　[第三阶段验证报告](第三阶段验证.md)　·　[捕获时差](results/config_a/phase3/capture_timing.csv)　·　[指标与加密解](results/config_a/phase3/comparison.csv)

**[打开 A2 三维回放与曲线对照](results/config_a/phase2/index.html)**　·　[第二阶段验证报告](第二阶段验证.md)　·　[指标对照](results/config_a/phase2/comparison.csv)　·　[逐项检查](results/config_a/phase2/checks.csv)

本地 `main` 分支以[动力学建模报告 v3.5](../毕设论文/动力学建模报告_v3.5-20261227.md)为依据，实施计划见[技术路线](../docs/Chrono物理仿真_可行性讨论总结.md)。[第一阶段](第一阶段验证.md)完成两星自由刚体和已知载荷验证，保留[基础运动回放](results/config_a/index.html)。第二阶段完成关闭捕获的中心正碰，包含法向接触、无惯性串联缓冲、垫锁止和机构限位。第三阶段完成中心捕获、界面拉伸、回程过渡和并联固定装置。第四阶段已完成偏心正碰与斜碰的三维受力、黏滑摩擦、摩擦退场及附加力矩验证。第五阶段复核偏心斜碰、高速触限、捕获失败和再次接触。B4～B6 为原工况号，均使用配置 A。

## 论文符号与数据接口

[参数和结果字段表](cases/symbols.csv)对应第 2.11 节和第 3.2 节。第六阶段同步导出 [symbols.csv](results/config_a/phase6/symbols.csv)。星号代表卫星名前缀，问号代表单一坐标分量。输入 JSON、对照脚本和既有 CSV 列名继续兼容 Python v3.5。修订标识中的 `eq47a` 是历史数据标识，最新稳定判据见式（2-48）。

| 物理量 | 程序约定 |
| --- | --- |
| 坐标和速度 | `guide_axis`、`target_normal` 为本体系 $\boldsymbol a_R,\boldsymbol n_T$。变换后为 $\boldsymbol a,\boldsymbol n$。`State.omega` 为本体系 $\boldsymbol\omega_i$，`Pose.omega` 为惯性系 $\boldsymbol\Omega_i$。`V_P` 是两星在 P 点的刚体速度差，`v_r` 还包含 $u\boldsymbol a$。 |
| 法向载荷 | `normal_N` 对应 $F_n$，包含弹性项 $F_{ne}$ 和阻尼项。`pressure_N` 对应压缩载荷 $N_+$ 或其峰值。摩擦限幅只用 $\mu N_+$。Python 对照列分别为 `normal_force_n` 和 `compression_n`。 |
| 串联求解 | `projection` 为 $a_n$，`F_qe`、`F_se` 为弹性载荷，`eta_q` 为 $\eta_0+\eta_1 q^{1.35}$。`Rate.drive` 为扣除弹性项后的净驱动力，运动时对应 $F_{qd}$ 或 $F_{sd}$，止挡或锁止时可由约束承载。`residual` 为 $r(u)$。$C_n=c_n\delta^{1.5}$ 用在式（3-2）的单调性检查。 |
| 切向与连接 | `F_tr` 为试算力，`F_t` 为限幅后的未加权量，`F_f` 为实际摩擦力。`rest` 为 $\boldsymbol p_{a0}$，`deformation` 为 $\boldsymbol e$，`anchor_rate` 为其变化率。`Branch.contact`、`Frame.fa` 分别对应 $\boldsymbol F_{Rc},\boldsymbol F_{Ra}$，目标端取反。目标端附加力矩已计入 $\boldsymbol M_{Ta}$。 |
| 能量平衡 | $V_t,V_a,D_t,D_a$ 均为未加权量。总储能中使用 $wV_t+\lambda V_a$。$E_d$ 积分的是 $D_n+D_q+D_s+wD_t+\lambda D_a$，$w=1-\lambda$。`Branch` 的三项切向耗散已经乘过 $w$，累计时不可重复加权。`energy_error_J` 时程为式（3-7）的 $r_E=E-E(0)+E_d-W_\lambda$。 |

历史视频和工况简表中的初始 α、β、γ 分别指碰撞倾角、接近方向偏差和导轨倾角。该组角度中的 β 以度计，论文捕获标志 $\beta$ 由 `bonded` 表示。新版回放直接标注角度名称。本地答辩视频和静帧已按新定义重新导出。

## 本机运行

双击 `results/config_a/phase6/index.html` 可在支持 WebGL 的浏览器中离线回放，支持自动分镜、事件跳转、旋转缩放、全屏及高清截图。姿态以四元数球面插值恢复，平动和标量按相邻实算帧插值。变速与定格仅用于展示，定量分析以保存的求解步和事件表为准。第一阶段自由运动保留在原基准回放。

回放默认轴向放大 3 倍，可切换到真实比例。标准机构与垫圆柱初长分别为 50 和 5 mm，A6 采用 10 mm 短行程。完整外壳外保留 8 圈细弹簧、刚性支撑板和两根金色固定支杆。橙色半椭球只示意贴合。导出的静帧与视频采用 3 倍显示，机器人显示位置及支杆长度同步调整，读数保持实算值。论文和答辩请优先使用第六阶段素材。

双击 `results/config_a/phase5/index.html` 查看三组工况。默认停在 B6 拒绝捕获的瞬间，虚线标出切速门限。选择“分离”和“末态”检查固定装置力，切换 B5 后选择“再次触限”查看第二次到达行程上限。

双击 `results/config_a/phase4/index.html` 查看 A4 偏心正碰和 A5 斜碰。选择 A5 的“转黏着”“再滑移”“完全接入”或“姿态峰值”观察摩擦退出与姿态变化。箭头分别缩放示意法向与切向力，图表按 SI 数据换算。输入文件中的机器人位置由程序按指定法向间隙重新瞄准，实际初值见结果目录内的 `case.json`。

双击 `results/config_a/phase3/index.html` 可查看两组捕获时刻和速度过零曲线。选择 A6 的“拉力峰值”查看拉伸。金色线用于示意固定装置接入程度。A3 对默认 Python 结果有两项行程差超过 1 μm，程序保留提示并同时检查全程加密解，详见[检查表](results/config_a/phase3/checks.csv)。

双击 `results/config_a/phase2/index.html` 可在支持 WebGL 的浏览器中离线查看。选择“最大行程”观察 A2 的剩余行程，切换“10 mm 短行程”观察止挡承担载荷后释放。A2 可切换曲线指标或勾选“仅看差值”。

在本目录 PowerShell 中任选一条运行。计算会更新对应阶段的同名输出。

```powershell
.\运行配置A.ps1                    # 默认执行第六阶段，从前五阶段已保存的结果生成汇总与回放
.\运行配置A.ps1 -Phase 5           # 重新计算第五阶段，使用随工程保存的 v3.5 参考数据
.\运行配置A.ps1 -Phase 5 -RefreshReference  # 同时在同级 satellite-collision-simulator/.venv 中重算参考数据
.\运行配置A.ps1 -Phase 4           # 第四阶段，可附加 -RefreshReference
.\运行配置A.ps1 -Phase 3           # 第三阶段，可附加 -RefreshReference
.\运行配置A.ps1 -Phase 2           # 第二阶段，可附加 -RefreshReference
.\运行配置A.ps1 -Phase 1           # 第一阶段
.\运行配置A.ps1 -TestOnly          # 六个阶段的单元测试
```

本机已有 `.conda`。另建 Windows x64 环境时先执行 `conda create --prefix .\.conda --file .\conda-win-64.lock -y`。Chrono 积分不读取参考程序或参考时程。参考数据仅用于事后对照，输入校验不匹配时用 `-RefreshReference` 更新。显示库随工程保存，见 [Three.js 许可](vendor/LICENSE)。第五阶段重算参考数据还会读取同级 `毕设论文/v3.5仿真报告-20261220/data` 的原批次 JSON 和全工况指标 CSV。默认运行无需原批次文件。

第六阶段不重新积分。若改动了工况或模型，请先复跑对应阶段，再生成汇总。第六阶段读取结果并核对配置、参考记录、判定及三档步长数据，更新 CSV、JSON、SVG 和离线 HTML。PNG 和 MP4 为独立导出，更新步骤见[答辩素材说明](答辩素材说明.md)。

## 模块

| 文件 | 职责 |
| --- | --- |
| [输入工况](cases/phase1.json) · [参数读取](config_a/scenarios.py) | SI 单位、惯量张量、初始位置、速度、本体系角速度和标量在前的四元数 |
| [引擎](config_a/bodies.py) | 两星建模、快照重建、世界系力与自由力偶、共点反向载荷、单步推进 |
| [运动学](config_a/geometry.py) | 瞄准、足端和随动平面的间隙、相对速度、锚点误差率 |
| [守恒量](config_a/diagnostics.py) · [验证器](config_a/phase1.py) | 解析对照、误差预算、多步长复算与原始数据导出 |
| [显示几何](config_a/visuals.py) · [回放生成](config_a/replay.py) | 按两星实算位姿驱动网格，显示几何不参与求解 |
| [测试](tests/config_a/test_phase1.py) | 施力符号、三轴惯量、姿态和重建等单元检查 |
| [第二阶段输入](cases/phase2.json) · [计算入口](config_a/phase2.py) | A2 和三组补充试验、步长收敛与计算记录 |
| [法向接触](config_a/interface.py) · [串联支路](config_a/series.py) | 界面力与共同载荷求根、分支速率和止挡反力 |
| [事件](config_a/events.py) · [推进](config_a/advance.py) | 处理端点、回退重算和离散锁止，向两星施加共点反向力 |
| [参考导出](tools/reference_a2.py) · [对比](config_a/compare.py) · [回放](config_a/buffer_replay.py) · [第二阶段测试](tests/config_a/test_phase2.py) | 在独立环境生成 v3.5 结果，比较事件、峰值与同步时程，检查力学约束 |
| [第三阶段输入](cases/phase3.json) · [入口](config_a/phase3.py) · [捕获推进](config_a/capture.py) · [固定装置](config_a/attachment.py) | A3/A6 的速度过零、锚点零位、两组独立过渡、压拉切换、稳定判定 |
| [独立参考](tools/reference_capture.py) · [对照](config_a/compare_capture.py) · [回放](config_a/capture_replay.py) · [测试](tests/config_a/test_phase3.py) | 默认 BDF、过零短窗口与全程加密解，保留原始超差项 |
| [第四阶段输入](cases/phase4.json) · [入口](config_a/phase4.py) · [黏滑摩擦](config_a/friction.py) · [三维推进](config_a/spatial.py) | 运动接触点、耦合求根、切向变形、摩擦退场、三向锚点力与力矩 |
| [过程核对](config_a/spatial_checks.py) · [测试](tests/config_a/test_phase4.py) · [参考](tools/reference_spatial.py) · [对照](config_a/compare_spatial.py) · [回放](config_a/spatial_replay.py) | 角动量与功率、三轴补充、切速门限、有无摩擦配对、时程和事件差异 |
| [第五阶段输入](cases/phase5.json) · [计算入口](config_a/phase5.py) · [补充算例](config_a/boundary_probes.py) · [测试](tests/config_a/test_phase5.py) | 记录每段接触、过零判据、触限与分离，复核临界角和再次接触 |
| [原工况复算](tools/reference_limits.py) · [补充参考](tools/reference_probes.py) · [验证](config_a/compare_limits.py) · [回放](config_a/limits_replay.py) | 比对事件序列、步长细化、同步时程、末态和捕获判定 |
| [第六阶段入口](config_a/phase6.py) · [论文图表](config_a/paper_figures.py) · [测试](tests/config_a/test_phase6.py) | 汇总五阶段检查记录，输出八工况简表、步长与事件数据和 SVG |
| [斜碰角度](config_a/incidence.py) · [几何与接触显示](config_a/view/exposed.js) | 区分速度、姿态和局部法线，按显示比例调整支路、本体与支杆 |
| [答辩回放](config_a/view/defense.html) · [导出脚本](tools/render_defense.cjs) | 双星运动回放、外露机构特写、时间映射、事件定格、高清静帧和视频 |

配置 A 的后续开发使用 `main`。配置 B 保存在 [config-b 分支](https://github.com/skm2333/satellite-chrono/tree/config-b)，原始基线仍由 `refs/tags/config-b` 标记。

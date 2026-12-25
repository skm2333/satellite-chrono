# 配置 A · 两星碰撞与连接的 Chrono 独立验证

**[打开 A2 三维回放与曲线对照](results/config_a/phase2/index.html)**　·　[第二阶段验证报告](第二阶段验证.md)　·　[指标对照](results/config_a/phase2/comparison.csv)　·　[逐项检查](results/config_a/phase2/checks.csv)

本地 `config-a` 分支以[动力学建模报告 v3.5](../毕设论文/动力学建模报告_v3.5-20261223.md)为依据，实施计划见[技术路线](../docs/Chrono物理仿真_可行性讨论总结.md)。[第一阶段](第一阶段验证.md)完成两星自由刚体和已知载荷验证，保留[基础运动回放](results/config_a/index.html)。第二阶段完成关闭捕获的中心正碰，包含法向接触、无惯性串联缓冲、垫锁止和机构限位。捕获、拉伸、固定装置及斜碰尚未接入。

## 本机运行

双击 `results/config_a/phase2/index.html` 可在支持 WebGL 的浏览器中离线查看。选择“最大行程”观察 A2 的剩余行程，切换“10 mm 短行程”观察止挡承担载荷后释放。A2 可切换曲线指标或勾选“仅看差值”。

在本目录 PowerShell 中任选一条运行。计算会更新对应阶段的同名输出。

```powershell
.\运行配置A.ps1                    # 重新计算第二阶段，使用随工程保存的 v3.5 参考数据
.\运行配置A.ps1 -RefreshReference  # 同时在同级 satellite-collision-simulator/.venv 中重算参考数据
.\运行配置A.ps1 -Phase 1           # 第一阶段
.\运行配置A.ps1 -TestOnly          # 两阶段单元测试
```

本机已有 `.conda`。另建 Windows x64 环境时先执行 `conda create --prefix .\.conda --file .\conda-win-64.lock -y`。Chrono 积分不读取参考程序或参考时程。参考数据仅用于事后对照，输入校验不匹配时用 `-RefreshReference` 更新。显示库随工程保存，见 [Three.js 许可](vendor/LICENSE)。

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

配置 B 已冻结在 [GitHub 的 config-b 标签](https://github.com/skm2333/satellite-chrono/tree/config-b)。日常使用只需当前分支。需要查阅旧工程时，可在同级空闲路径另行检出该标签。

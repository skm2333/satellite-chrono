# 配置 A · 两星碰撞与连接的 Chrono 独立验证

**[打开两星三维回放](results/config_a/index.html)**　·　[第一阶段验证报告](第一阶段验证.md)　·　[逐项检查](results/config_a/checks.csv)　·　[误差收敛](results/config_a/convergence.csv)

本地 `config-a` 分支以[动力学建模报告 v3.5](../毕设论文/动力学建模报告_v3.5-20261223.md)为依据，实施计划见[技术路线](../docs/Chrono物理仿真_可行性讨论总结.md)。第一阶段已建立两颗六自由度刚体，完成自由运动、已知载荷和转动验证。自由接近算到预定的初触时刻。后续将接入无惯性串联支路、接触与捕获，不在此阶段预测碰撞力。

## 本机运行

双击 `results/config_a/index.html` 即可离线查看，浏览器需要启用 WebGL。页面右侧可切换全景、跟随和正侧视图。自由接近默认按 0.05 倍速播放，正侧视图便于观察间隙。五组轨迹均由 PyChrono 直接计算。

在本目录 PowerShell 中运行以下命令，约需数十秒，重新生成 `results/config_a` 下同名基准结果。加 `-TestOnly` 仅运行单元测试。

```powershell
.\运行配置A.ps1
```

本机已有 `.conda`。另建 Windows x64 环境时先在新目录执行 `conda create --prefix .\.conda --file .\conda-win-64.lock -y`。项目不依赖同级 Python 求解器或它输出的时程。显示库随工程保存，见 [Three.js 许可](vendor/LICENSE)。

## 模块

| 文件 | 职责 |
| --- | --- |
| [输入工况](cases/phase1.json) · [参数读取](config_a/scenarios.py) | SI 单位、惯量张量、初始位置、速度、本体系角速度和标量在前的四元数 |
| [引擎](config_a/bodies.py) | 两星建模、快照重建、世界系力与自由力偶、共点反向载荷、单步推进 |
| [运动学](config_a/geometry.py) | 瞄准、足端和随动平面的间隙、相对速度、锚点误差率 |
| [守恒量](config_a/diagnostics.py) · [验证器](config_a/phase1.py) | 解析对照、误差预算、多步长复算与原始数据导出 |
| [显示几何](config_a/visuals.py) · [回放生成](config_a/replay.py) | 按两星实算位姿驱动网格，显示几何不参与求解 |
| [测试](tests/config_a/test_phase1.py) | 施力符号、三轴惯量、姿态和重建等单元检查 |

配置 B 已冻结在 [GitHub 的 config-b 标签](https://github.com/skm2333/satellite-chrono/tree/config-b)。日常使用只需当前分支。需要查阅旧工程时，可在同级空闲路径另行检出该标签。

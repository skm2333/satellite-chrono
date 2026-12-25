"""Write an offline report using only data from the current run."""
from html import escape


def table(head, rows):
    headings = "".join(f"<th>{escape(t)}</th>" for t in head)
    body = "".join("<tr>"+"".join(f"<td>{escape(str(v))}</td>" for v in row)+"</tr>" for row in rows)
    return f'<div class="scroll"><table><thead><tr>{headings}</tr></thead><tbody>{body}</tbody></table></div>'


def graph(title, series, xmax, ymin, ymax, xlabel):
    """An analytic line with superimposed, independently sampled simulation points."""
    def x(u):
        return 49+408*u/xmax

    def y(v):
        return 202-176*(v-ymin)/(ymax-ymin)

    s = [f'<figure><figcaption>{title}</figcaption><svg role="img" aria-label="{title}" viewBox="0 0 480 252">']
    for i in range(5):
        v = ymin+(ymax-ymin)*i/4
        u = xmax*i/4
        s += [f'<path d="M49 {y(v)}H457" stroke="#d4e0e5"/>',
              f'<text x="40" y="{y(v)+4}" text-anchor="end">{v:g}</text>',
              f'<text x="{x(u)}" y="222" text-anchor="middle">{u:g}</text>']
    for color, line, points in series:
        if line:
            coords = " ".join(f"{x(u):.3f},{y(v):.3f}" for u, v in points)
            s.append(f'<polyline points="{coords}" stroke="{color}" stroke-width="2" fill="none"/>')
        else:
            for u, v in points:
                s.append(f'<circle cx="{x(u)}" cy="{y(v)}" r="3.1" fill="{color}" stroke="white"><title>{u:.5g} → {v:.7g}</title></circle>')
    s.append(f'<text x="253" y="246" text-anchor="middle">{xlabel}</text></svg></figure>')
    return "".join(s)


def write_report(out, run, free, forces, springs, contacts):
    fine = springs[-1]
    status = "全部通过" if run["passed"] else "有检查未通过"
    n = len(run["checks"])
    ok = sum(c["passed"] for c in run["checks"])
    html = """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Chrono 基础一致性验证</title>
<style>
*{box-sizing:border-box}body{background:#eef3f5;color:#182e40;font:16px/1.7 "Microsoft YaHei",sans-serif;margin:0}
main{max-width:1060px;margin:24px auto;padding:clamp(16px,4vw,44px);background:#fff}
header{border-top:5px solid #126663}h1{font-size:clamp(25px,4vw,36px);margin:8px 0}h2{font-size:21px;margin:30px 0 8px}
p{margin:8px 0 14px}small,footer{font-size:14px;color:#526978}a{color:#126663}
strong{color:#126663} .fail{color:#ae3514}.scroll{overflow:auto}
table{border-collapse:collapse;width:100%;font:14px/1.5 "Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums}
th,td{text-align:right;border-bottom:1px solid #dce6ea;white-space:nowrap;padding:8px}
th:first-child,td:first-child{text-align:left}th{background:#edf4f6;font-weight:600}
.charts{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,355px),1fr));gap:16px}
figure{margin:8px 0;border:1px solid #dce6ea;padding:10px;break-inside:avoid}figcaption{font-weight:bold}
svg{width:100%;display:block}text{font-size:13px;fill:#526978}
summary{cursor:pointer;color:#126663;font-weight:bold}details,footer{margin-top:24px}
@media print{body{background:white}main{margin:0;padding:0}h2{break-after:avoid}tr{break-inside:avoid}}
</style><main>"""
    cls = "" if run["passed"] else "fail"
    html += f"""<header><p><small>空间机器人碰撞附着与连接过程　/　基础验证</small></p>
<h1>Chrono 基础一致性验证</h1>
<strong class="{cls}">{status}　{ok} / {n} 项检查</strong>
<p>PyChrono {run['pychrono']}（{run['build']}）　Python {run['python']}　SMC · Bullet · 线性化隐式 Euler</p></header>
<p>四组试验分别核对惯性运动、偏心施力、导轨缓冲和弹性接触。通过条件是本工程的数值检查阈值，未涉及整机捕获及实物安全限值。</p>
<h2>01　自由运动</h2>
<p>机器人初始位置为 −1.9 m，沿 X 轴以 −0.10 m/s 远离静止的目标星。以 2 ms 步长推进 10 s，末位置为 {free[-1]['x_m']:.9f} m，理论值为 −2.900 m。全程最大位置误差为 {max(r['position_error_m'] for r in free):.3g} m，最多出现 {max(r['contacts'] for r in free)} 个接触点。 <a href="free_motion.csv">时程数据</a></p>
<h2>02　已知力与力矩</h2>
<p>向 10 kg 刚体施加沿 +X 的 2.6 N 力。作用点沿 +Y 偏移 50 mm 时，按右手定则产生负 Z 向力矩。绕 Z 轴的质心惯量为 0.13 kg·m²。 <a href="known_forces.csv">施力数据</a></p>"""
    html += table(["偏心距 / mm", "实测 aₓ / (m/s²)", "实测 Mz / (N·m)", "理论 Mz / (N·m)", "实测 αz / (rad/s²)", "理论 αz / (rad/s²)"],
                  [[f"{1000*r['arm_y_m']:.0f}"]+[f"{r[k]:.8g}" for k in
                    ("ax_m_s2","torque_z_Nm","torque_ref_Nm","alpha_z_rad_s2","alpha_ref_rad_s2")] for r in forces])
    html += """<h2>03　单级弹簧阻尼</h2>
<p>2 kg 滑块沿移动副运动，刚度 100 N/m，阻尼 20 N·s/m。初始伸长 10 mm，由静止释放。下图使用最细步长，误差按各步长的全部时间点计算。 <a href="spring_damper.csv">时程数据</a>　<a href="convergence.csv">步长对照</a></p>
<small><b style="color:#13658a">━ 解析解</b>　<b style="color:#bf521e">● Chrono 采样点</b></small><div class="charts">"""
    for key, ref, name, low, high in [("x_m","x_ref_m","轴向位移 / mm",-2,10),
                                       ("v_m_s","v_ref_m_s","轴向速度 / (mm/s)",-36,4)]:
        html += graph(name, [("#13658a", True, [(r["t_s"], r[ref]*1000) for r in fine[::8]]),
                             ("#bf521e", False, [(r["t_s"], r[key]*1000) for r in fine[::100]])],
                      1.6, low, high, "时间 / s")
    html += "</div>" + table(["步长 / ms", "最大位移误差 / mm", "最大速度误差 / (mm/s)"],
                             [[f"{v*1000:.6g}" for v in r.values()] for r in run["convergence"]])
    html += f"""<h2>04　Hertz 弹性压入</h2>
<p>球与盒面在静止状态下取样，关闭摩擦和黏附。等效半径 {run['sphere_radius_m']*1000:g} mm，泊松比 {run['poisson_ratio']}，两侧杨氏模量均为 {run['young_modulus_Pa']/1e6:.6g} MPa。用指令压入量按 F = 2 × 10⁶ δ<sup>1.5</sup>（SI）计算参考力。另设 1 mm 正间隙作为对照。 <a href="hertz.csv">接触数据</a></p>"""
    html += table(["指令压入 / mm", "检测压入 / mm", "理论力 / N", "Chrono 法向力 / N", "相对误差"],
                  [[f"{r['indent_m']*1000:g}" if r["indent_m"] else "正间隙",
                    f"{r['measured_m']*1000:.8f}", f"{r['force_ref_N']:.7f}", f"{r['force_N']:.7f}",
                    f"{r['relative_error']:.6%}" if r["indent_m"] else "—"] for r in contacts])
    html += '<details'+('' if run['passed'] else ' open')+'><summary>逐项检查与容差</summary>'
    html += table(["算例", "检查量", "实测值", "上限", "单位", "结论"],
                  [[c["case"],c["quantity"],f"{c['value']:.5g}",f"{c['limit']:.5g}",c["unit"],
                    "通过" if c["passed"] else "未通过"] for c in run["checks"]])
    html += """</details><footer>本页随仿真自动生成。<a href="checks.csv">检查记录</a>　<a href="summary.json">运行信息</a></footer></main></html>"""
    (out / "report.html").write_text(html, encoding="utf-8")

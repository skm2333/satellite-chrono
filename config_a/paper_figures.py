"""Editable SVG figures in physical units, from saved trajectories with no time shifting."""
from xml.sax.saxutils import escape
import csv
import re

INK="#182d43"
MUTED="#475c70"
BLUE="#165f9c"
ORANGE="#b7481b"
GRID="#d9e1e8"


class Figure:
    def __init__(self):
        self.items=['<svg xmlns="http://www.w3.org/2000/svg" width="1800" height="940" viewBox="0 0 1800 940">',
                    '<rect width="1800" height="940" fill="white"/>',
                    '<g font-family="Arial, Microsoft YaHei, sans-serif" fill="#182d43">']

    def text(self,x,y,s,size=30,color=INK,anchor="start",weight=400):
        label = re.sub(r"([A-Za-z])_([A-Za-z+])",
                       r'\1<tspan baseline-shift="sub" font-size="72%">\2</tspan>',
                       escape(str(s)))
        self.items.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{weight}" '
                          f'fill="{color}" text-anchor="{anchor}">{label}</text>')

    def line(self,x1,y1,x2,y2,color=GRID,w=2,dash="none"):
        self.items.append(f'<path d="M{x1:g},{y1:g} L{x2:g},{y2:g}" fill="none" '
                          f'stroke="{color}" stroke-width="{w}" stroke-dasharray="{dash}"/>')

    def dot(self,x,y,color,r=10):
        self.items.append(f'<circle cx="{x:g}" cy="{y:g}" r="{r}" fill="{color}" stroke="white" stroke-width="2"/>')

    def save(self,path):
        path.write_text("\n".join(self.items+["</g></svg>"]),encoding="utf8")


def outcomes(folder,metrics):
    """Compare operating regimes. Very small inter-solver differences stay in the raw data."""
    fig=Figure()
    fig.text(66,75,"工况",34,weight=600)
    fig.text(296,75,"最大缓冲行程 s_p / mm",34,weight=600)
    fig.text(880,75,"压缩载荷 N_+ 峰值 / N",34,weight=600)
    fig.text(1450,75,"10 s 末态",34,weight=600)
    for x,step in [(300,10),(884,60)]:
        for i in range(6):
            fig.line(x+88*i,151,x+88*i,797,GRID)
            fig.text(x+88*i,134,str(i*step),27,MUTED,"middle")
    for j,r in enumerate(metrics):
        y=191+80*j
        fig.text(66,y+11,r["case"],33,INK,weight=600)
        fig.text(134,y+10,{"A2":"回弹","A3":"中心","A4":"偏心","A5":"斜碰","A6":"短行程",
                    "B4":"偏心斜碰","B5":"高速偏心","B6":"高速斜碰"}[r["case"]],26,MUTED)
        for x,value,limit in [(300,r["stroke_mm"],50),(884,r["pressure_N"],300)]:
            end=x+440*value/limit
            color=ORANGE if r["stroke_hits"] else BLUE
            fig.line(x,y,end,y,color,22)
            fig.text(end+16,y+10,f"{value:.1f}",28,INK)
        state=r["outcome"] if r["captured"] else ("关闭捕获，分离" if r["case"]=="A2" else "拒绝捕获，分离")
        fig.text(1450,y+11,state,31,INK)
    fig.line(60,824,1738,824)
    for i,(color,label) in enumerate(((BLUE,"未触限"),(ORANGE,"发生触限"))):
        x=66+i*228
        fig.line(x,880,x+53,880,color,18)
        fig.text(x+74,890,label,28)
    fig.text(594,890,"图中数值取自 Chrono。两套仿真的捕获、分离及稳定判定一致。",28,MUTED)
    fig.save(folder/"01_outcomes.svg")


def series(path):
    with path.open(encoding="utf-8-sig",newline="") as f:
        return list(csv.DictReader(f))


def pair(folder,phase,meta,keys,panels,xs,filename):
    fig=Figure()
    traces={}
    for k in keys:
        traces[k]=[series(phase/k/"history.csv"),series(phase/"reference"/(k+".csv"))]
    for j,k in enumerate(keys):
        color=[BLUE,ORANGE][j]
        x=150+j*325
        fig.line(x,65,x+84,65,color,6)
        fig.text(x+108,76,k,34,color,weight=600)
    fig.line(950,65,1050,65,INK,5)
    fig.text(1072,76,"Chrono",32)
    fig.line(1290,65,1390,65,INK,5,"18 12")
    fig.text(1410,76,"Python v3.5",32)
    for i,(title,a,b,factor,ys) in enumerate(panels):
        left=146+882*i
        w,h=708,560
        def X(v):
            return left+w*(v-xs[0])/(xs[-1]-xs[0])
        def Y(v):
            return 748-h*(v-ys[0])/(ys[-1]-ys[0])
        fig.text(left,144,"("+"ab"[i]+")   "+title,35,weight=600)
        for v in ys:
            y=Y(v)
            fig.line(left,y,left+w,y,MUTED if v==0 else GRID)
            fig.text(left-19,y+10,f"{v:g}",29,MUTED,"end")
        for j,v in enumerate(xs):
            x=X(v)
            fig.line(x,Y(ys[-1]),x,748,GRID if j else MUTED)
            fig.text(x,794,f"{v:g}",29,MUTED,"middle")
        fig.text(left+w/2,850,"仿真时间 t / ms",33,INK,"middle")
        if a=="tangent_speed_mps":
            fig.line(left,Y(10),left+w,Y(10),MUTED,3,"6 9")
            fig.text(left+18,Y(10)-14,"捕获门限 v_c",27,MUTED)
        for j,k in enumerate(keys):
            color=[BLUE,ORANGE][j]
            for index,field in enumerate((a,b)):
                pts=[]
                for row in traces[k][index]:
                    t=float(row["time_s"])*1000
                    if xs[0]<=t<=xs[-1]:
                        value=float(row[field])*factor
                        if not ys[0]-1e-7<=value<=ys[-1]+1e-7:
                            raise ValueError((k,field,value))
                        pts.append(f"{X(t):.2f},{Y(value):.2f}")
                if len(pts)<2:
                    raise ValueError(field)
                # White dashed underlay separates overlapping traces.
                for width,col in ([(6,color)] if not index else [(8,"white"),(3,color)]):
                    dash='stroke-dasharray="17 11"' if index else ""
                    fig.items.append(f'<polyline points="{" ".join(pts)}" fill="none" stroke="{col}" '
                                     f'stroke-linejoin="round" stroke-width="{width}" {dash}/>')
        if a in ("normal_speed_mps","tangent_speed_mps"):
            for j,k in enumerate(keys):
                x=X(meta[k]["chrono_ms"])
                v=0 if i==0 else meta[k]["zero_vt_mmps"]
                color=[BLUE,ORANGE][j]
                fig.dot(x,Y(v),color,10)
                if i:
                    fig.text(x+22,Y(v)-18,f"{v:.2f}",28,color,weight=600)
    text="圆点为各工况的法向速度过零点。切速读数单位为 mm/s。" if keys[0]=="B5" else (
        "正行程表示压缩，负行程表示捕获后越过初始位置的回程。" if keys[0]=="A3" else
        "两套仿真的曲线基本重合，比较时未平移时间轴。")
    fig.text(900,913,text,28,MUTED,"middle")
    fig.save(folder/filename)


def create(out,metrics):
    folder=out/"figures"
    folder.mkdir(exist_ok=True)
    outcomes(folder,metrics)
    meta={r["case"]:r for r in metrics}
    pair(folder,out.parent/"phase5",meta,["B5","B6"],[
        ("法向速度 v_n / (mm/s)","normal_speed_mps","normal_speed_mps",1000,[-200,-150,-100,-50,0,50,100,150]),
        ("切向速率 ‖v_t‖ / (mm/s)","tangent_speed_mps","tangent_speed_mps",1000,[0,5,10,15,20,25,30,35,40])],
        [245,247,249,251,253,255],"02_threshold.svg")
    pair(folder,out.parent/"phase4",meta,["A4","A5"],[
        ("摩擦力 ‖F_f‖ / N","friction_N","tangent_force_n",1,[0,.5,1,1.5,2,2.5]),
        ("目标星合力矩 ‖M_T‖ / (N·m)","target_moment_Nm","target_moment_nm",1,[0,2,4,6,8])],
        [150,200,250,300,350,400,450,500],"03_spatial.svg")
    pair(folder,out.parent/"phase3",meta,["A3","A6"],[
        ("缓冲机构行程 s / mm","stroke_m","stroke_m",1000,[-20,-10,0,10,20,30,40,50]),
        ("法向载荷 F_n / N","normal_N","normal_force_n",1,[-50,0,50,100,150,200,250,300])],
        [150,250,350,450,550,650],"04_stroke.svg")

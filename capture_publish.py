"""Publish the offline capture viewer from the retained high-resolution results."""

from dataclasses import asdict
import json
from buffer_model import Config, MOUNT_X, RADIUS, T_FACE, part_list, mass_properties
from geometry import FOOT_BACK
from capture_motion import ROOT, OUT, FINE
from capture_verify import read

FIELDS = (
    "time_s",
    "gap_m",
    "vn",
    "vt",
    "s_m",
    "q_m",
    "stretch_m",
    "pressure_N",
    "pull_N",
    "fixture_N",
    "fa_x",
    "error_m",
    "rate",
    "fa_y",
    "fa_z",
)
NAMES = {
    "center": "中心捕获",
    "short": "短行程",
    "off": "关闭捕获",
    "adhesive": "仅黏附",
    "fixture": "仅固定",
    "slow_side": "低切速",
    "miss": "超门限",
}


def compact(sample):
    values = [sample[k] or 0 for k in FIELDS]
    for b in ("base", "slider", "head", "target"):
        values.extend(sample[b + "_" + k] for k in ("x", "y", "z", "qw", "qx", "qy", "qz"))
    # Keep all event times at full precision.
    return [values[0]] + [round(v, 12) for v in values[1:]]


def publish():
    summary = json.loads((OUT / "summary.json").read_text(encoding="utf-8"))
    if summary["failures"]:
        raise ValueError("Checks failed")
    metrics = read("metrics.csv")
    scenes = []
    for m in metrics:
        if m["h_s"] != FINE:
            continue
        k = m["key"]
        samples = read(k + ".csv")
        series = [compact(row) for row in samples]
        scenes.append(dict(name=NAMES[k], stats=m, series=series))
    cfg = Config("center", 0.3)
    parts = {k: [asdict(p) for p in ps] for k, ps in part_list(cfg).items()}
    # Remove the decorative front guide caps. The released slider may pass zero.
    parts["base"] = [p for p in parts["base"] if p["color"] != "ba8844"]
    reject = next(
        e["time_s"] for e in read("events.csv") if e["case"] == "miss" and e["event"] == "rejected"
    )
    data = dict(
        reject=reject,
        summary=summary,
        parts=parts,
        scenes=scenes,
        face=T_FACE,
        foot_back=FOOT_BACK,
        radius=RADIUS,
        mount=MOUNT_X - mass_properties(cfg)[0][1],
    )
    template = (ROOT / "capture_replay.html").read_text(encoding="utf-8")
    previous = (ROOT / "buffer_replay.html").read_text(encoding="utf-8")

    def shared(start, stop):
        i = previous.index(start)
        return previous[i : previous.index(stop, i)]

    # Share camera controls, materials, model construction and the local Three.js build.
    template = template.replace("/*STYLE*/", shared("<style>", "</style>")[7:])
    template = template.replace(
        "<!--VIEW-->", shared('<div id="fallback"', '\n</div>\n<div class="timeline">')
    )
    template = template.replace("/*CAMERA*/", shared("function activate(", " paint3D=r=>{"))
    template = template.replace("/*VISUALS*/", (ROOT / "satellites.js").read_text(encoding="utf-8"))
    vendor = ROOT / "vendor"
    lib = (
        "/*\n"
        + (vendor / "LICENSE").read_text(encoding="utf-8")
        + "\n*/\n"
        + (vendor / "three.min.js").read_text(encoding="utf-8")
    )
    template = template.replace("/*LIBRARY*/", lib)
    template = template.replace(
        "/*DATA*/", json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    )
    (OUT / "index.html").write_text(template, encoding="utf-8")
    print(OUT / "index.html")


if __name__ == "__main__":
    publish()

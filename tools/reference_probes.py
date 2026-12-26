"""Short-window independent evaluations in the v3.5 interpreter."""
from math import cos,sin,radians
from reference_limits import OUT,ReferenceConfig,run_reference,digest,asdict,json


def export():
    base=dict(robot_position=None,target_contact=(-1.8,.5,0.),target_anchor=(-1.8,.5,0.),
              max_step=.00025,rtol=1e-9,atol=1e-11)
    results=[]
    for yaw in (-4.731,-4.732,None):
        if yaw is None:
            c=ReferenceConfig(**base,robot_velocity=(.015,0,0),initial_gap=.006,
                 robot_quaternion=(cos(.3),0.,0.,-sin(.3)),robot_omega=(0.,0.,5.),end=1.65)
        else:
            a=radians(yaw)
            c=ReferenceConfig(**base,target_normal=(-cos(a),-sin(a),0.),
                              robot_velocity=(.5,0.,0.),end=.32)
        result=run_reference(c)
        events=[]
        h=result.history
        for e in result.events:
            if e.name in ("contact_start","normal_zero","capture","capture_rejected","contact_end","stroke_upper"):
                row=h.iloc[(h.time_s-e.time).abs().argmin()]
                events.append(dict(event=e.name,time_s=e.time,vt_mps=row.tangent_speed_mps,
                                   gap_m=row.gap_m,margin_mps=c.capture_tangent_speed-row.tangent_speed_mps))
        print(yaw,[(r["event"],r["time_s"]) for r in events],flush=True)
        results.append(dict(yaw_deg=yaw,inputs=asdict(c),events=events))
    (OUT/"probes.json").write_text(json.dumps(results,indent=2,allow_nan=False)+"\n",encoding="utf8")


if __name__=="__main__":
    export()

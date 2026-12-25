"""Step the four-body assembly. All force, work and limit checks are diagnostics."""

from dataclasses import asdict
from math import isfinite
from buffer_model import Assembly, Config, KQ, KS, EXP, Q_MAX, END_TOL, elastic, viscosity
from geometry import M_R
from cases import K_HERTZ, V
from impact import contact_radius

CASES = (
    Config("normal", 0.30),
    Config("fast", 0.50),
    Config("short", 0.30, 0.010),
    Config("reversible", 0.30, lock_pad=False),
)
STEPS = (1e-4, 5e-5, 2.5e-5)
FINE = STEPS[-1]
DURATION = 1.2


def energy(masses, state):
    _, _, _, _, s, q, g, *v = state
    kinetic = 0.5 * sum(m * u * u for m, u in zip(masses, v))
    return (
        kinetic
        + 0.4 * K_HERTZ * max(0.0, -g) ** 2.5
        + 0.5 * KS * s * s
        + KQ * max(0.0, q) ** (EXP + 1) / (EXP + 1)
    )


def simulate(cfg, h, keep=False, preload=0.0, duration=DURATION):
    with contact_radius():
        a = Assembly(cfg, visuals=keep)
        if preload:
            if not (0 < preload < Q_MAX and cfg.speed == 0):
                raise ValueError("Preload test requires a stationary rig and partial compression")
            a.head.SetPos(a.head.GetPos() - V(preload, 0, 0))
        return advance(a, h, keep, duration)


def advance(a, h, keep, duration):
    cfg = a.cfg
    mr, ms, mh, mt = a.masses
    z = a.state()
    q_init = z[5]
    e0 = energy(a.masses, z)
    p0 = M_R * cfg.speed
    ds_loss = dq_loss = surface_loss = qs_loss = ss_loss = 0.0
    impulse = stroke_impulse = pad_impulse = 0.0
    s_over = q_over = lock_error = momentum_error = force_error = action_error = 0.0
    residual = max_res = spin = lateral = 0.0
    max_s = max_q = max_f = max_rs = max_rq = 0.0
    max_s_t = max_q_t = max_f_t = 0.0
    touch = first_sep = last_sep = lock = stop = release = None
    on = False
    geo_touch = geo_end = geo_first_end = None
    geo_count = 0
    q_limit_time = None
    previous_ds = None
    episodes = 0
    series, events = [], []
    contact_interval = 0.0
    stride = max(1, round(0.0005 / h))
    n = round(duration / h)
    # Rows carry the start-of-step geometry and forces over the following interval.
    # State changes caused by an accepted step are recorded at its END.
    for i in range(n + 1):
        t = i * h
        x, y, zhead, w, s, q, g, vr, vs, vh, vt = z
        ds, dq = vr - vs, vs - vh
        locked = a.locked
        s_over = max(s_over, -s, s - cfg.limit)
        q_over = max(q_over, -q, q - Q_MAX)
        if locked:
            lock_error = max(lock_error, abs(q - Q_MAX))
        if s > max_s + 1e-13:
            max_s, max_s_t = s, t
        if q > max_q + 1e-13:
            max_q, max_q_t = q, t
        momentum_error = max(momentum_error, abs(mr * vr + ms * vs + mh * vh + mt * vt - p0))
        mechanical = energy(a.masses, z)
        residual = mechanical + ds_loss + dq_loss + surface_loss + ss_loss + qs_loss - e0
        max_res = max(max_res, abs(residual))
        if not isfinite(mechanical + residual):
            raise ArithmeticError((cfg.key, i))
        if i == n:
            if keep:
                series.append(
                    dict(
                        series[-1],
                        time_s=t,
                        base_x=x,
                        slider_x=y,
                        head_x=zhead,
                        target_x=w,
                        s_m=s,
                        q_m=q,
                        gap_m=g,
                        base_v=vr,
                        slider_v=vs,
                        head_v=vh,
                        target_v=vt,
                        s_rate=ds,
                        q_rate=dq,
                        locked=int(locked),
                        energy_J=mechanical,
                        s_damping_J=ds_loss,
                        q_damping_J=dq_loss,
                        interface_J=surface_loss,
                        s_stop_J=ss_loss,
                        q_stop_J=qs_loss,
                        residual_J=residual,
                        contact_N=None,
                        s_load_N=None,
                        q_load_N=None,
                        s_stop_N=None,
                        q_stop_N=None,
                    )
                )
            break
        a.step(h)
        nxt = a.state()
        vr1, vs1, vh1, vt1 = nxt[7:]
        f = a.target.GetContactForce().x
        rs = a.gs.GetReaction2().force.z
        rq = a.gq.GetReaction2().force.z
        cs = viscosity(s, ds, False, cfg)
        cq = viscosity(q, dq, True, cfg)
        fs = elastic(s, False) + cs * ds + rs
        fq = elastic(q, True) + cq * dq + rq
        force_error = max(
            force_error,
            abs(mr * (vr1 - vr) / h + fs),
            abs(ms * (vs1 - vs) / h - fs + fq),
            abs(mh * (vh1 - vh) / h - fq + f),
            abs(mt * (vt1 - vt) / h - f),
        )
        action_error = max(action_error, abs(a.head.GetContactForce().x + f))
        if f < -1e-8:
            raise RuntimeError("Attractive force before capture")
        if f > max_f:
            max_f, max_f_t = f, t
        max_rs = max(max_rs, abs(rs))
        max_rq = max(max_rq, abs(rq))
        # Use geometric zero-crossings for physical episodes. Preserve raw
        # contact-force starts/ends separately (Bullet can flicker near g=0).
        if g > 0 >= nxt[6] or g <= 0 < nxt[6]:
            zero = t + h * g / (g - nxt[6])
            if g > 0:
                geo_count += 1
                if geo_touch is None:
                    geo_touch = zero
                events.append((zero, "touch", geo_count))
            else:
                if geo_first_end is None:
                    geo_first_end = zero
                geo_end = zero
                events.append((zero, "open", geo_count))
        # Detect all force intervals, including the short initial rebounds.
        if (f > 0) != on:
            on = f > 0
            if on:
                if touch is None:
                    touch = t
                episodes += 1
            else:
                if first_sep is None:
                    first_sep = t
                last_sep = t
            events.append((t, "contact" if on else "separation", episodes))
        if on:
            contact_interval += h
        if keep and (
            i % stride == 0
            or (touch is not None and t < touch + 0.055)
            or (s >= cfg.limit * 0.95)
            or (events and abs(events[-1][0] - t) < 1.1 * h)
            or (ds >= 0 and vr1 - vs1 < 0)
            or (previous_ds is not None and previous_ds > 0 >= ds)
            or (s < cfg.limit - END_TOL and nxt[4] >= cfg.limit - END_TOL)
        ):
            series.append(
                dict(
                    time_s=t,
                    base_x=x,
                    slider_x=y,
                    head_x=zhead,
                    target_x=w,
                    s_m=s,
                    q_m=q,
                    gap_m=g,
                    base_v=vr,
                    slider_v=vs,
                    head_v=vh,
                    target_v=vt,
                    s_rate=ds,
                    q_rate=dq,
                    locked=int(locked),
                    contact_N=f,
                    s_load_N=fs,
                    q_load_N=fq,
                    s_stop_N=rs,
                    q_stop_N=rq,
                    energy_J=mechanical,
                    s_damping_J=ds_loss,
                    q_damping_J=dq_loss,
                    interface_J=surface_loss,
                    s_stop_J=ss_loss,
                    q_stop_J=qs_loss,
                    residual_J=residual,
                )
            )
        previous_ds = ds
        if q_limit_time is None and nxt[5] >= Q_MAX - END_TOL:
            q_limit_time = (i + 1) * h
            events.append((q_limit_time, "pad_limit", 1))
        if not locked and a.locked:
            lock = (i + 1) * h
            events.append((lock, "pad_lock", 1))
        if stop is None and nxt[4] >= cfg.limit - END_TOL:
            stop = (i + 1) * h
            events.append((stop, "stop", 1))
        elif stop is not None and release is None and nxt[4] < cfg.limit - 1e-9:
            release = (i + 1) * h
            events.append((release, "release", 1))
        if i % stride == 0:
            for b in a.bodies:
                spin = max(spin, b.GetAngVelParent().Length())
                vel = b.GetPosDt()
                lateral = max(lateral, abs(vel.y), abs(vel.z))
        impulse += f * h
        stroke_impulse += max(rs, 0.0) * h
        pad_impulse += max(rq, 0.0) * h
        # Positive dissipation quadrature at force evaluation time. Measure the
        # signed kinetic loss of discrete stop impulses using midpoint velocity.
        ds_loss += cs * ds * ds * h
        dq_loss += cq * dq * dq * h
        surface_loss += (f - K_HERTZ * max(-g, 0.0) ** 1.5) * (vh - vt) * h
        ss_loss += rs * 0.5 * (ds + vr1 - vs1) * h
        qs_loss += rq * 0.5 * (dq + vs1 - vh1) * h
        z = nxt
    if keep:
        events.append((max_s_t, "max_stroke", 1))
        if max_f > 0:
            events.append((max_f_t, "peak", 1))
        events.sort()
    m = dict(
        **asdict(cfg),
        h_s=h,
        duration_s=n * h,
        initial_q_m=q_init,
        geo_touch_s=geo_touch,
        geo_first_end_s=geo_first_end,
        geo_last_end_s=geo_end,
        geo_episodes=geo_count,
        q_limit_s=q_limit_time,
        force_start_s=touch,
        first_end_s=first_sep,
        last_end_s=last_sep,
        episodes=episodes,
        loaded_s=contact_interval,
        lock_s=lock,
        stop_s=stop,
        release_s=release,
        max_s_m=max_s,
        max_s_time_s=max_s_t,
        max_q_m=max_q,
        max_q_time_s=max_q_t,
        end_s_m=s,
        end_q_m=q,
        end_locked=locked,
        peak_N=max_f,
        peak_s=max_f_t,
        impulse_Ns=impulse,
        s_stop_peak_N=max_rs,
        q_stop_peak_N=max_rq,
        s_stop_impulse_Ns=stroke_impulse,
        q_positive_impulse_Ns=pad_impulse,
        end_base_v=vr,
        end_slider_v=vs,
        end_head_v=vh,
        end_target_v=vt,
        end_gap_m=g,
        initial_energy_J=e0,
        end_energy_J=mechanical,
        interface_J=surface_loss,
        s_damping_J=ds_loss,
        q_damping_J=dq_loss,
        s_stop_J=ss_loss,
        q_stop_J=qs_loss,
        end_residual_J=residual,
        max_residual_J=max_res,
        bal_error_N=force_error,
        momentum_error_Ns=momentum_error,
        pair_error_N=action_error,
        s_violation_m=s_over,
        q_violation_m=q_over,
        lock_drift_m=lock_error,
        spin_rad_s=spin,
        lateral_m_s=lateral
    )
    return m, series, events

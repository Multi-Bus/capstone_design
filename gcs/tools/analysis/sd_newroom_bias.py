"""UWB range bias of one tag from its SD log, new room (2026-11-29). Plain Python, no numpy.

python -I -X utf8 sd_newroom_bias.py SESSION.log [SESSION2.log ...] --mark 0 0
       [--anchors ../앵커좌표_1129.csv] [--ant-ground 0.095] [--ant-offset 0.045]
       [--frame-wall 30690=20:35:49.24] [--heading 20:29=180 --heading 20:38:30=0] [--split 20:38:30]
 (frame->wall: the laptop line "TT-D-ERG 켬: 프레임 N" names a start frame about 143 frames (2.9 s) AHEAD of the time it
  is logged; the tag's ttd_on / tg_deny event frame is the one that matches the laptop time. 2026-11-29: 30690 = 20:35:49.24.)

What it does
 1. STATIC GROUND segments: 1 s bins where FC height < --ground-h, FC x/y move < --still, yaw steady.
    Split on arm change, FC jump, yaw change, range jump, --split times. Segments are merged into PLACEMENTS
    (same file, nothing happened in between). A placement is "at mark" at file start and after the drone was
    carried / turned by hand (FC position or yaw jump, height up while disarmed); after a landing it is not.
 2. Per placement and anchor: n, median, 10 % trimmed mean, std, expected = 3D distance anchor -> (mark, ant-ground),
    bias = measured - expected. Also the tag's own fix (Q lines) vs the mark, and a "free solve": x, y and ONE common
    range bias from the 3 ranges at the known antenna height (exactly determined: it says how much of the per-anchor
    pattern looks like a common bias and how much like a placement offset).
 3. HOVERS (armed, GUIDED, FC height --hover-h, |vz| < --vz): truth = mark + R(theta) (FC xy - FC xy at takeoff).
    theta (FC frame -> map) is fitted from FC vs UWB (Q) motion during the hover (free translation). The FC frame
    is fixed at FC boot, so one theta per file: the best-conditioned hover fit is used for all hovers in the file
    (--theta forces it). Antenna height model --hover-height: ground = ant-ground + (FC h - FC h on ground before
    takeoff) [default], fc = FC h + ant-offset, range = tag height (rangefinder + tag offset) + (ant-ground - its
    ground value). LOWER CONFIDENCE: optical-flow drift moves the truth by 10-30 cm over 30 s.
 4. Summary table, recommended --range-bias per heading (= -median of the per-anchor at-mark ground biases) and
    a flag for any anchor more than --flag cm away from the median of the other anchors.
Map frame: x forward, y right (m), headings in degrees from +x toward +y; FC frame: x north (= nose at FC boot), y east.
SD lines used: R,frame,anchor,mm,valid,... | C,frame,x,y,z(NED mm),vx,vy,vz,roll,pitch,yaw(cdeg),pos_age,att_age,mode,armed,...
               Q,frame,x,y,residual,used,status,height,fc_x,fc_y,fc_age (mm) | E,frame,name,a,b | TF_INFO,...
"""
import argparse
import bisect
import math
import os
import statistics as st

GUIDED, BIN = 4, 50


# ------------------------------------------------------------------ input
def load_anchors(path):
    out = {}
    with open(path, encoding="utf-8-sig") as f:
        for line in f:
            p = [s.strip() for s in line.strip().split(",")]
            if len(p) >= 4 and p[0][:1] in "Aa" and p[0][1:].isdigit():
                out[int(p[0][1:])] = (float(p[1]), float(p[2]), float(p[3]))
    if not out:
        raise SystemExit(f"no anchors in {path}")
    return out


def num(s):
    try:
        return int(s)
    except ValueError:
        return None


def parse_log(path):
    d = dict(path=path, info={}, C=[], R={}, Q={}, E=[], fps=50.0)
    for line in open(path, encoding="utf-8", errors="replace"):
        p = line.strip().split(",")
        k = p[0]
        if k == "C" and len(p) >= 15:
            v = [num(s) for s in p[1:16]]
            if v[0] is None or v[1] is None or v[2] is None or v[3] is None or v[12] is None or v[13] is None:
                continue
            yaw = v[9] / 100.0 if v[9] is not None else None
            d["C"].append((v[0], v[1] / 1000, v[2] / 1000, -v[3] / 1000, (v[6] or 0) / 1000, yaw, v[12], v[13]))
        elif k == "R" and len(p) >= 5:
            fr, an, mm, ok = num(p[1]), num(p[2]), num(p[3]), p[4]
            if fr is not None and an is not None and mm is not None and ok == "1" and 0 < mm < 60000:
                d["R"].setdefault(fr, {})[an] = mm / 1000
        elif k == "Q" and len(p) >= 8:
            v = [num(s) for s in p[1:11]] + [None] * 3
            if None in v[:7]:
                continue
            fc = (v[7] / 1000, v[8] / 1000) if v[7] is not None and v[8] is not None and v[9] is not None and 0 <= v[9] < 500 else None
            d["Q"][v[0]] = dict(x=v[1] / 1000, y=v[2] / 1000, res=v[3] / 1000, status=v[5], h=v[6] / 1000, fc=fc)
        elif k == "E" and len(p) >= 5 and num(p[1]) is not None:
            d["E"].append((num(p[1]), p[2], num(p[3]), num(p[4])))
        elif k == "TF_INFO":
            for kv in p[1:]:
                if "=" in kv:
                    a, b = kv.split("=", 1)
                    d["info"][a] = b
    d["C"].sort()
    d["Cf"] = [c[0] for c in d["C"]]
    try:
        d["fps"] = 1e6 / float(d["info"].get("frame_us", 20000))
    except ValueError:
        pass
    return d


def state(d, fr, tol=5):
    """FC line at or just before this frame."""
    i = bisect.bisect_right(d["Cf"], fr) - 1
    if i < 0 or fr - d["Cf"][i] > tol:
        return None
    return d["C"][i]


# ------------------------------------------------------------------ small math
def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def rot(t_deg, x, y):
    c, s = math.cos(math.radians(t_deg)), math.sin(math.radians(t_deg))
    return c * x - s * y, s * x + c * y


def trimmed(v, frac=0.1):
    v = sorted(v)
    k = int(len(v) * frac)
    return st.fmean(v[k:len(v) - k]) if len(v) > 2 * k else st.fmean(v)


def sd(v):
    return st.pstdev(v) if len(v) > 1 else 0.0


def dist3(p, a):
    return math.sqrt((p[0] - a[0]) ** 2 + (p[1] - a[1]) ** 2 + (p[2] - a[2]) ** 2)


def gauss(A, b):
    n = len(b)
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for c in range(n):
        piv = max(range(c, n), key=lambda i: abs(M[i][c]))
        if abs(M[piv][c]) < 1e-12:
            return None
        M[c], M[piv] = M[piv], M[c]
        for i in range(n):
            if i != c:
                f = M[i][c] / M[c][c]
                M[i] = [M[i][j] - f * M[c][j] for j in range(n + 1)]
    return [M[i][n] / M[i][i] for i in range(n)]


def free_solve(ranges, anchors, h, x0=0.0, y0=0.0):
    """x, y and one common bias b (measured = true + b) from >= 3 ranges at known antenna height."""
    ids = [a for a in sorted(ranges) if a in anchors]
    if len(ids) < 3:
        return None
    x, y, b = x0, y0, 0.0
    for _ in range(30):
        A = [[0.0] * 3 for _ in range(3)]
        g = [0.0] * 3
        for a in ids:
            ax, ay, az = anchors[a]
            dd = max(1e-3, math.sqrt((x - ax) ** 2 + (y - ay) ** 2 + (h - az) ** 2))
            j = [(x - ax) / dd, (y - ay) / dd, 1.0]
            e = ranges[a] - dd - b
            for i in range(3):
                g[i] += j[i] * e
                for m in range(3):
                    A[i][m] += j[i] * j[m]
        s = gauss(A, g)
        if s is None:
            return None
        x, y, b = x + s[0], y + s[1], b + s[2]
        if max(abs(v) for v in s) < 1e-7:
            break
    if not (abs(x) < 100 and abs(y) < 100 and abs(b) < 5):
        return None
    return x, y, b


def fit_rotation(pairs):
    """pairs of (FC xy, UWB xy). Free translation. -> theta deg, scale, misfit (scale fitted), misfit (scale 1), FC spread."""
    if len(pairs) < 10:
        return None
    ux = st.fmean(p[0][0] for p in pairs)
    uy = st.fmean(p[0][1] for p in pairs)
    vx = st.fmean(p[1][0] for p in pairs)
    vy = st.fmean(p[1][1] for p in pairs)
    U = [(p[0][0] - ux, p[0][1] - uy) for p in pairs]
    V = [(p[1][0] - vx, p[1][1] - vy) for p in pairs]
    sc = sum(u[0] * v[0] + u[1] * v[1] for u, v in zip(U, V))
    sx = sum(u[0] * v[1] - u[1] * v[0] for u, v in zip(U, V))
    uu = sum(u[0] ** 2 + u[1] ** 2 for u in U)
    if uu < 1e-9:
        return None
    th = math.degrees(math.atan2(sx, sc))
    scale = math.hypot(sc, sx) / uu

    def mis(s):
        e = 0.0
        for u, v in zip(U, V):
            rx, ry = rot(th, u[0], u[1])
            e += (v[0] - s * rx) ** 2 + (v[1] - s * ry) ** 2
        return math.sqrt(e / len(U))

    return dict(theta=th, scale=scale, mis=mis(scale), mis1=mis(1.0), spread=math.sqrt(uu / len(U)),
                uwb_spread=math.sqrt(sum(v[0] ** 2 + v[1] ** 2 for v in V) / len(V)), n=len(pairs))


# ------------------------------------------------------------------ time
def hms_to_s(s):
    p = s.split(":")
    if len(p) < 2:
        raise ValueError(s)
    return int(p[0]) * 3600 + int(p[1]) * 60 + (float(p[2]) if len(p) > 2 else 0.0)


class Clock:
    def __init__(self, spec, fps):
        self.ok = bool(spec)
        self.fps = fps
        if self.ok:
            f, w = spec.split("=")
            self.f0, self.w0 = int(f), hms_to_s(w)

    def wall(self, fr):
        return self.w0 + (fr - self.f0) / self.fps

    def fmt(self, fr):
        if not self.ok:
            return f"f{fr}"
        t = self.wall(fr)
        return f"{int(t // 3600) % 24:02d}:{int(t % 3600 // 60):02d}:{t % 60:04.1f}"

    def to_frame(self, s):
        """'HH:MM[:SS]' (needs --frame-wall) or a frame number."""
        if ":" in s:
            if not self.ok:
                raise SystemExit(f"time {s} needs --frame-wall")
            return int(round(self.f0 + (hms_to_s(s) - self.w0) * self.fps))
        return int(s)


def hdg_label(h):
    if h is None:
        return "?"
    return {0: "+x", 90: "+y", 180: "-x", -180: "-x", -90: "-y"}[int(wrap(90 * round(h / 90)))]


# ------------------------------------------------------------------ segmentation
def bins_of(d, a):
    out = {}
    for c in d["C"]:
        out.setdefault(c[0] // BIN, []).append(c)
    summ = {}
    for b, cs in out.items():
        xs, ys, hs = [c[1] for c in cs], [c[2] for c in cs], [c[3] for c in cs]
        yaws = [c[5] for c in cs if c[5] is not None]
        yspan = max(abs(wrap(y - yaws[0])) for y in yaws) * 2 if yaws else 0.0
        armed = {c[7] for c in cs}
        s = dict(b=b, n=len(cs), x=st.median(xs), y=st.median(ys), h=st.median(hs), hmax=max(hs),
                 span=max(max(xs) - min(xs), max(ys) - min(ys)), yaw=st.median(yaws) if yaws else None,
                 yspan=yspan, armed=max(armed), mixed_arm=len(armed) > 1)
        s["static"] = (s["n"] >= 5 and s["hmax"] < a.ground_h and s["span"] < a.still and s["yspan"] < 3.0
                       and not s["mixed_arm"])
        s["air"] = any(c[7] and c[3] > a.ground_h for c in cs)
        s["carry"] = (s["armed"] == 0 and not s["static"] and
                      (s["hmax"] > a.ground_h or s["span"] > 0.3 or s["yspan"] > 20.0))
        hv = [c for c in cs if c[7] and (a.any_mode or c[6] == GUIDED) and a.hover_h[0] <= c[3] <= a.hover_h[1]
              and abs(c[4]) < a.vz]
        s["hover"] = len(hv) >= 0.8 * len(cs) and len(cs) >= 5
        summ[b] = s
    return summ


def bin_ranges(d, b):
    out = {}
    for fr in range(b * BIN, (b + 1) * BIN):
        for an, m in d["R"].get(fr, {}).items():
            out.setdefault(an, []).append(m)
    return {an: st.median(v) for an, v in out.items()}


def find_static(d, bs, a, splits):
    segs, cur = [], None
    for b in sorted(bs):
        s = bs[b]
        if not s["static"]:
            if cur:
                segs.append(cur)
                cur = None
            continue
        rr = bin_ranges(d, b)
        brk = cur is None or b != cur["bins"][-1] + 1 or s["armed"] != cur["armed"]
        if not brk:
            if math.hypot(s["x"] - cur["x"], s["y"] - cur["y"]) > 0.05:
                brk = True
            elif s["yaw"] is not None and cur["yaw"] is not None and abs(wrap(s["yaw"] - cur["yaw"])) > 10:
                brk = True
            elif any(b * BIN > f >= cur["bins"][-1] * BIN for f in splits):
                brk = True
            else:
                for an, m in rr.items():
                    hist = cur["rr"].get(an, [])
                    if len(hist) >= 3 and abs(m - st.median(hist)) > a.range_jump:
                        brk = True
        if brk:
            if cur:
                segs.append(cur)
            cur = dict(bins=[b], armed=s["armed"], x=s["x"], y=s["y"], yaw=s["yaw"], rr={})
        else:
            cur["bins"].append(b)
        for an, m in rr.items():
            cur["rr"].setdefault(an, []).append(m)
    if cur:
        segs.append(cur)
    out = []
    for g in segs:
        bl = g["bins"][1:-1]               # drop one transition bin at each end
        if len(bl) * BIN / d["fps"] < a.min_seg:
            continue
        f0, f1 = bl[0] * BIN, (bl[-1] + 1) * BIN - 1
        cs = [c for c in d["C"] if f0 <= c[0] <= f1]
        yaws = [c[5] for c in cs if c[5] is not None]
        out.append(dict(f0=f0, f1=f1, armed=g["armed"], x=st.median(c[1] for c in cs), y=st.median(c[2] for c in cs),
                        h=st.median(c[3] for c in cs), yaw=st.median(yaws) if yaws else None))
    return out


def find_hovers(d, bs, a):
    hb = sorted(b for b, s in bs.items() if s["hover"])
    groups, cur = [], []
    for b in hb:
        if cur and b - cur[-1] > 2:
            groups.append(cur)
            cur = []
        cur.append(b)
    if cur:
        groups.append(cur)
    return [dict(f0=g[0] * BIN, f1=(g[-1] + 1) * BIN - 1) for g in groups if len(g) * BIN / d["fps"] >= a.min_seg]


def placements(d, bs, segs):
    """merge static segments into placements; decide at-mark."""
    pls, on_mark, prev = [], None, None
    for s in segs:
        lo = prev["f1"] if prev else (d["Cf"][0] if d["Cf"] else 0)
        between = [b for b in bs if lo // BIN < b < s["f0"] // BIN]
        last_air = max((b for b in between if bs[b]["air"]), default=None)
        # carried / turned by hand: disarmed and moving, not within 3 s after flying (touchdown transient)
        last_carry = max((b for b in between if bs[b]["carry"]
                          and not any(bs[k]["air"] for k in range(b - 3, b + 1) if k in bs)), default=None)
        yaw_jump = (prev is not None and s["yaw"] is not None and prev["yaw"] is not None
                    and abs(wrap(s["yaw"] - prev["yaw"])) > 30)
        if prev is None:
            why, on_mark, new = "file start", True, True
        elif (last_carry is not None and (last_air is None or last_carry > last_air)) or (yaw_jump and last_air is None):
            why, on_mark, new = "re-placed by hand", True, True
        elif last_air is not None:
            why, on_mark, new = "landed", False, True
        elif math.hypot(s["x"] - prev["x"], s["y"] - prev["y"]) > 0.05 or (
                s["yaw"] is not None and prev["yaw"] is not None and abs(wrap(s["yaw"] - prev["yaw"])) > 10):
            why, new = "moved? (FC jump, no flight)", True
        else:
            why, new = "", False
        if new:
            pls.append(dict(segs=[s], on_mark=on_mark, why=why))
        else:
            pls[-1]["segs"].append(s)
        prev = s
    for p in pls:
        p["f0"], p["f1"] = p["segs"][0]["f0"], p["segs"][-1]["f1"]
        p["yaw"] = p["segs"][0]["yaw"]
        last = p["segs"][-1]
        p["fc_end"] = (last["x"], last["y"], last["h"])
        p["dur"] = sum(s["f1"] - s["f0"] + 1 for s in p["segs"]) / d["fps"]
    return pls


# ------------------------------------------------------------------ statistics
def frames_in(d, f0, f1, segs=None):
    spans = [(s["f0"], s["f1"]) for s in segs] if segs else [(f0, f1)]
    return [fr for fr in d["R"] if any(lo <= fr <= hi for lo, hi in spans)]


def anchor_stats(samples):
    """samples: {anchor: [(measured, expected)]}"""
    out = {}
    for an, v in samples.items():
        if not v:
            continue
        m = [x[0] for x in v]
        b = [x[0] - x[1] for x in v]
        out[an] = dict(n=len(v), med=st.median(m), trim=trimmed(m), std=sd(m), exp=st.median(x[1] for x in v),
                       bias=st.median(b), bias_trim=trimmed(b), bstd=sd(b))
    return out


def q_stats(d, frs):
    q = [d["Q"][f] for f in frs if f in d["Q"]]
    ok = [x for x in q if x["status"] == 0]
    if not ok:
        return dict(n=0, tot=len(q))
    return dict(n=len(ok), tot=len(q), x=st.median(x["x"] for x in ok), y=st.median(x["y"] for x in ok),
                res=st.median(x["res"] for x in ok), h=st.median(x["h"] for x in ok))


def print_anchor_table(stt, ind="   "):
    print(f"{ind}anchor    n   median   trim10  std cm   expect | bias med  trim  (cm)")
    for an in sorted(stt):
        s = stt[an]
        print(f"{ind}A{an}    {s['n']:5d}  {s['med']:7.3f}  {s['trim']:7.3f}  {100 * s['std']:5.1f}   {s['exp']:7.3f} | "
              f"{100 * s['bias']:+6.1f}  {100 * s['bias_trim']:+6.1f}")


# ------------------------------------------------------------------ main
def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("logs", nargs="+", help="SD session logs (split from UWBLOG.BIN), in time order")
    ap.add_argument("--mark", nargs=2, type=float, default=(0.0, 0.0), metavar=("X", "Y"), help="mark in map m")
    ap.add_argument("--anchors", default=os.path.join(here, "..", "앵커좌표_1129.csv"))
    ap.add_argument("--ant-ground", type=float, default=0.095, help="antenna height when on the ground (m)")
    ap.add_argument("--ant-offset", type=float, default=0.045, help="antenna above FC height (m), --hover-height fc")
    ap.add_argument("--hover-height", choices=("ground", "fc", "range"), default="ground")
    ap.add_argument("--frame-wall", help="FRAME=HH:MM:SS.sss, e.g. 30833=20:35:49.245 (A1 frame numbers)")
    ap.add_argument("--heading", action="append", default=[],
                    help="TIME=DEG: from this time the drone faced DEG in the map (0 = +x, 180 = -x). Repeatable")
    ap.add_argument("--split", action="append", default=[], help="TIME: force a segment break (wall or frame)")
    ap.add_argument("--theta", type=float, help="force FC->map rotation (deg) instead of fitting it")
    ap.add_argument("--fit-scale", action="store_true", help="also scale FC displacement by the fitted scale")
    ap.add_argument("--fly-heading", type=float, default=0.0, help="heading the flights will use (deg), for RECOMMEND")
    ap.add_argument("--ground-h", type=float, default=0.15)
    ap.add_argument("--still", type=float, default=0.03, help="max FC x/y span in a 1 s bin (m)")
    ap.add_argument("--range-jump", type=float, default=0.20, help="split when a 1 s range median jumps (m)")
    ap.add_argument("--min-seg", type=float, default=5.0, help="min segment length (s)")
    ap.add_argument("--hover-h", nargs=2, type=float, default=(0.8, 1.2))
    ap.add_argument("--vz", type=float, default=0.15)
    ap.add_argument("--any-mode", action="store_true", help="hover in any flight mode, not only GUIDED")
    ap.add_argument("--flag", type=float, default=5.0, help="flag an anchor this many cm from the others")
    ap.add_argument("--anchor-z", action="append", default=[], help="override an anchor height, e.g. A2=2.20 (what-if)")
    a = ap.parse_args()

    anchors = load_anchors(a.anchors)
    for s in a.anchor_z:
        k, z = s.split("=")
        an = int(k.strip().lstrip("Aa"))
        anchors[an] = (anchors[an][0], anchors[an][1], float(z))
    mx, my = a.mark
    files = [parse_log(p) for p in a.logs]
    clock = Clock(a.frame_wall, files[0]["fps"])
    splits = [clock.to_frame(s) for s in a.split]
    headings = sorted((clock.to_frame(h.split("=")[0]), float(h.split("=")[1])) for h in a.heading)

    def heading_set(fr):
        h = None
        for f, deg in headings:
            if f <= fr:
                h = deg
        return h

    print(f"anchors {os.path.basename(a.anchors)}: " + "  ".join(f"A{k} ({v[0]:+.3f},{v[1]:+.3f},{v[2]:.2f})" for k, v in sorted(anchors.items())))
    print(f"mark ({mx:+.2f},{my:+.2f}), antenna on ground {a.ant_ground:.3f} m, hover antenna height model '{a.hover_height}'"
          + (f", wall clock from frame {clock.f0} = {clock.fmt(clock.f0)} ({clock.fps:.0f} frames/s)" if clock.ok else ""))
    exp_mark = {an: dist3((mx, my, a.ant_ground), xyz) for an, xyz in anchors.items()}
    print("expected ranges at the mark on the ground: " + "  ".join(f"A{an} {v:.3f}" for an, v in sorted(exp_mark.items())))

    rows = []          # summary rows
    print("\n== files")
    for i, d in enumerate(files, 1):
        d["idx"] = i
        fr = sorted(d["R"])
        if not fr:
            print(f"[{i}] {os.path.basename(d['path'])}: no ranges")
            continue
        cfg = [e for e in d["E"] if e[1] == "uwb_cfg"]
        opt = [e for e in cfg if e[2] == 0]
        print(f"[{i}] {os.path.basename(d['path'])}: fw {d['info'].get('fw', '?')} tag id {d['info'].get('id', '?')} | frames "
              f"{fr[0]}-{fr[-1]} ({(fr[-1] - fr[0]) / d['fps']:.0f} s) " + (f"wall {clock.fmt(fr[0])}-{clock.fmt(fr[-1])} " if clock.ok else "")
              + f"| C {len(d['C'])} R-frames {len(fr)} Q {len(d['Q'])} | uwb_cfg {len(cfg)}"
              + (f" (first {clock.fmt(cfg[0][0])}, antenna offset {opt[-1][3] / 1000:.3f} m)" if cfg and opt else ""))

    for d in files:
        if not d["R"] or not d["C"]:
            continue
        i = d["idx"]
        bs = bins_of(d, a)
        segs = find_static(d, bs, a, splits)
        pls = placements(d, bs, segs)
        hovers = find_hovers(d, bs, a)
        d["pls"] = pls
        print(f"\n== [{i}] {os.path.basename(d['path'])}: {len(segs)} static ground segments -> {len(pls)} placements, {len(hovers)} hovers")
        for s in segs:
            print(f"   seg {clock.fmt(s['f0'])}-{clock.fmt(s['f1'])} {(s['f1'] - s['f0'] + 1) / d['fps']:5.0f} s  armed {s['armed']}  "
                  f"FC ({s['x']:+.3f},{s['y']:+.3f}) h {s['h']:+.3f}  yaw {s['yaw'] if s['yaw'] is None else round(s['yaw'], 1)}")

        # ---- hover rotation fits first (one FC frame per file)
        for h in hovers:
            pairs = [(q["fc"], (q["x"], q["y"])) for f, q in d["Q"].items()
                     if h["f0"] <= f <= h["f1"] and q["status"] == 0 and q["fc"] is not None]
            h["fit"] = fit_rotation(pairs)
            refs = [p for p in pls if p["f1"] < h["f0"]]
            h["ref"] = refs[-1] if refs else None
        good = [h for h in hovers if h["fit"] and h["fit"]["spread"] >= 0.10]
        best = max(good, key=lambda h: h["fit"]["spread"] / max(h["fit"]["mis1"], 0.02), default=None)
        theta = a.theta if a.theta is not None else (best["fit"]["theta"] if best else None)
        theta_src = "--theta" if a.theta is not None else (f"fit of hover at {clock.fmt(best['f0'])}" if best else None)
        if theta is None:
            for p in pls:             # fall back: heading given by the user at a placement and the FC yaw there
                hs = heading_set(p["f0"])
                if hs is not None and p["yaw"] is not None and p["on_mark"]:
                    theta, theta_src = wrap(hs - p["yaw"]), f"--heading minus FC yaw at {clock.fmt(p['f0'])} (not fitted)"
                    break
        d["theta"] = theta
        print(f"   FC->map rotation for this file: " + (f"{theta:+.1f} deg ({theta_src})" if theta is not None else "unknown (no usable hover, no --heading)"))

        # ---- placements
        for k, p in enumerate(pls, 1):
            p["name"] = f"P{i}.{k}"
            hs = heading_set(p["f0"])
            ha = wrap(p["yaw"] + theta) if (theta is not None and p["yaw"] is not None) else None
            p["heading"] = hs if hs is not None else ha
            frs = frames_in(d, 0, 0, p["segs"])
            truth, conf = None, ""
            if p["on_mark"]:
                truth, conf = (mx, my), "at mark"
            else:
                prev_mark = [q for q in pls[:k - 1] if q["on_mark"]]
                if prev_mark and theta is not None:
                    r0 = prev_mark[-1]["fc_end"]
                    dx, dy = rot(theta, p["fc_end"][0] - r0[0], p["fc_end"][1] - r0[1])
                    truth, conf = (mx + dx, my + dy), "landed: truth = mark + R(theta) FC disp (LOW confidence)"
            print(f"\n -- {p['name']} {clock.fmt(p['f0'])}-{clock.fmt(p['f1'])} {p['dur']:.0f} s on ground ({len(p['segs'])} seg) | "
                  f"{p['why']} | FC yaw {p['yaw'] if p['yaw'] is None else round(p['yaw'], 1)}"
                  + f" | heading {('%.0f' % p['heading']) if p['heading'] is not None else '?'} ({hdg_label(p['heading'])}"
                  + (", set" if hs is not None else "") + (f"; yaw+theta {ha:.0f}" if ha is not None else "") + ")"
                  + f" | {conf or 'truth unknown'}")
            samples = {an: [] for an in anchors}
            for fr in frs:
                for an, m in d["R"][fr].items():
                    if an in anchors:
                        samples[an].append((m, dist3((truth[0], truth[1], a.ant_ground), anchors[an]) if truth else float("nan")))
            stt = anchor_stats(samples)
            if truth:
                print_anchor_table(stt)
            else:
                print("   " + "  ".join(f"A{an} n {s['n']} median {s['med']:.3f} std {100 * s['std']:.1f} cm" for an, s in sorted(stt.items())))
            qs = q_stats(d, frs)
            med = {an: s["med"] for an, s in stt.items()}
            fs = free_solve(med, anchors, a.ant_ground, mx, my)
            if qs["n"]:
                print(f"   tag fix (Q): ({qs['x']:+.3f},{qs['y']:+.3f}) n {qs['n']}/{qs['tot']} residual {100 * qs['res']:.1f} cm, "
                      f"tag height {qs['h']:.3f}" + (f" -> vs truth dx {100 * (qs['x'] - truth[0]):+.1f} dy {100 * (qs['y'] - truth[1]):+.1f} cm" if truth else ""))
            if fs:
                print(f"   free solve (x, y, common b) on medians at h {a.ant_ground:.3f}: ({fs[0]:+.3f},{fs[1]:+.3f}) b {100 * fs[2]:+.1f} cm"
                      + (f" -> position vs truth dx {100 * (fs[0] - truth[0]):+.1f} dy {100 * (fs[1] - truth[1]):+.1f} cm" if truth else ""))
            if k == 1:
                good_room = bool(fs) and abs(fs[2]) < 0.3 and math.hypot(fs[0] - mx, fs[1] - my) < 0.5
                ncfg = sum(1 for e in d["E"] if e[1] == "uwb_cfg")
                print(f"   ROOM CHECK: first placement {'IS' if good_room else 'is NOT'} consistent with these anchors at the mark "
                      f"(free solve within 0.5 m and |b| < 30 cm); uwb_cfg events in file: {ncfg}")
            rows.append(dict(kind="ground" if p["on_mark"] else ("landed" if truth else "ground?"), name=p["name"], f0=p["f0"], f1=p["f1"],
                             dur=p["dur"], heading=p["heading"], on_mark=p["on_mark"], stt=stt if truth else None,
                             free=fs, q=qs, truth=truth, clock=clock))

        # ---- hovers
        for k, h in enumerate(hovers, 1):
            name = f"H{i}.{k}"
            f = h["fit"]
            ref = h["ref"]
            print(f"\n -- {name} hover {clock.fmt(h['f0'])}-{clock.fmt(h['f1'])} {(h['f1'] - h['f0'] + 1) / d['fps']:.0f} s"
                  + (f" | takeoff from {ref['name']} ({'at mark' if ref['on_mark'] else 'NOT at mark'})" if ref else " | no ground reference"))
            if f:
                print(f"   rotation fit FC->UWB(Q) motion, free translation: theta {f['theta']:+.1f} deg, scale {f['scale']:.2f}, "
                      f"misfit {100 * f['mis']:.1f} cm (scale 1: {100 * f['mis1']:.1f}), FC spread {100 * f['spread']:.0f} cm, "
                      f"UWB spread {100 * f['uwb_spread']:.0f} cm, n {f['n']}"
                      + ("  <- ill-conditioned (FC barely moved)" if f["spread"] < 0.10 else "")
                      + ("  <- FC and UWB motion disagree" if f["mis1"] > 0.10 else ""))
            if not ref or not ref["on_mark"] or theta is None:
                print("   no truth (takeoff not at a mark or theta unknown): only the free solve below")
            scale = f["scale"] if (a.fit_scale and f) else 1.0
            r0 = ref["fc_end"] if ref else None
            q_ground = None
            if ref:
                qg = [d["Q"][fr]["h"] for fr in frames_in(d, 0, 0, ref["segs"]) if fr in d["Q"] and d["Q"][fr]["status"] == 0]
                q_ground = st.median(qg) if qg else None
            models = {"ground": lambda c, q: a.ant_ground + (c[3] - r0[2]) if r0 else None,
                      "fc": lambda c, q: c[3] + a.ant_offset,
                      "range": lambda c, q: (q["h"] + a.ant_ground - q_ground) if (q and q_ground is not None) else None}
            samp = {m: {an: [] for an in anchors} for m in models}
            free, blocks, hts, free_alt = [], {}, {m: [] for m in models}, {m: [] for m in models}
            for fr in sorted(frames_in(d, h["f0"], h["f1"])):
                c = state(d, fr)
                if c is None or not (c[7] and (a.any_mode or c[6] == GUIDED) and a.hover_h[0] <= c[3] <= a.hover_h[1] and abs(c[4]) < a.vz):
                    continue
                q = d["Q"].get(fr)
                truth = None
                if ref and ref["on_mark"] and theta is not None:
                    dx, dy = rot(theta, c[1] - r0[0], c[2] - r0[1])
                    truth = (mx + scale * dx, my + scale * dy)
                for m, fn in models.items():
                    hh = fn(c, q)
                    if hh is None:
                        continue
                    hts[m].append(hh)
                    if m != a.hover_height:
                        f2 = free_solve(d["R"][fr], anchors, hh, mx, my)
                        if f2:
                            free_alt[m].append(f2[2])
                    if truth:
                        for an, rr in d["R"][fr].items():
                            if an in anchors:
                                samp[m][an].append((rr, dist3((truth[0], truth[1], hh), anchors[an])))
                hh = models[a.hover_height](c, q)
                if hh is None:
                    continue
                fs = free_solve(d["R"][fr], anchors, hh, truth[0] if truth else mx, truth[1] if truth else my)
                if fs:
                    free.append((fs, truth))
                blk = int((fr - h["f0"]) / d["fps"] // 10)
                bk = blocks.setdefault(blk, dict(b={an: [] for an in anchors}, free=[], tr=[]))
                if truth:
                    bk["tr"].append(truth)
                    for an, rr in d["R"][fr].items():
                        if an in anchors:
                            bk["b"][an].append(rr - dist3((truth[0], truth[1], hh), anchors[an]))
                if fs:
                    bk["free"].append(fs[2])
            print("   antenna height median: " + ", ".join(f"{m} {st.median(v):.3f} m" for m, v in hts.items() if v)
                  + f"  (using '{a.hover_height}')")
            stt = anchor_stats(samp[a.hover_height]) if any(samp[a.hover_height].values()) else None
            if stt:
                print(f"   truth = mark + {scale:.2f} x R({theta:+.1f}) (FC xy - FC xy before takeoff)  [LOW confidence]")
                print_anchor_table(stt)
                for m in models:
                    if m != a.hover_height and any(samp[m].values()):
                        alt = anchor_stats(samp[m])
                        print(f"   (height model '{m}': bias " + "  ".join(f"A{an} {100 * s['bias']:+.1f}" for an, s in sorted(alt.items())) + " cm)")
            fb = [x[0][2] for x in free]
            if fb:
                fx = st.median(x[0][0] for x in free)
                fy = st.median(x[0][1] for x in free)
                off = [(x[0][0] - x[1][0], x[0][1] - x[1][1]) for x in free if x[1]]
                print(f"   free solve per frame (n {len(fb)}): common b median {100 * st.median(fb):+.1f} cm (std {100 * sd(fb):.1f}), "
                      f"position median ({fx:+.3f},{fy:+.3f})"
                      + (f", vs truth dx {100 * st.median(o[0] for o in off):+.1f} dy {100 * st.median(o[1] for o in off):+.1f} cm" if off else ""))
                alt = [f"'{m}' {100 * st.median(v):+.1f}" for m, v in free_alt.items() if v]
                if alt:
                    print("   (free b with height model " + ", ".join(alt) + " cm)")
            if blocks:
                print("   per 10 s: " + " | ".join(
                    f"{10 * b:3d}s " + (f"truth ({st.median(t[0] for t in v['tr']):+.2f},{st.median(t[1] for t in v['tr']):+.2f}) " if v["tr"] else "")
                    + " ".join(f"A{an}{100 * st.median(x):+.0f}" for an, x in sorted(v["b"].items()) if x)
                    + (f" b{100 * st.median(v['free']):+.0f}" if v["free"] else "") for b, v in sorted(blocks.items())) + " (cm)")
            rows.append(dict(kind="hover", name=name, f0=h["f0"], f1=h["f1"], dur=(h["f1"] - h["f0"] + 1) / d["fps"],
                             heading=(ref["heading"] if ref else None), on_mark=False, stt=stt,
                             free=(None, None, st.median(fb)) if fb else None, q=None, truth=None, clock=clock))

    # ------------------------------------------------------------------ summary
    print("\n== SUMMARY (cm; bias = measured - expected, negative = range reads short)")
    print(f"  {'what':22s} {'time':19s} {'dur':>5s} {'hdg':>4s} " + " ".join(f"{'A%d med±std' % an:>13s}" for an in sorted(anchors))
          + f" {'free b':>7s} {'tag fix vs mark':>16s}")
    for r in rows:
        tag = {"ground": "ground at mark", "landed": "ground landed (low)", "ground?": "ground, no truth",
               "hover": "hover (low)"}[r["kind"]]
        cols = " ".join((f"{100 * r['stt'][an]['bias']:+6.1f}±{100 * r['stt'][an]['bstd']:4.1f}  " if r["stt"] and an in r["stt"] else f"{'-':>13s}")
                        for an in sorted(anchors))
        fb = f"{100 * r['free'][2]:+6.1f}" if r["free"] else "     -"
        qo = (f"({100 * (r['q']['x'] - r['truth'][0]):+4.0f},{100 * (r['q']['y'] - r['truth'][1]):+4.0f})"
              if r["q"] and r["q"].get("n") and r["truth"] else "")
        print(f"  {r['name'] + ' ' + tag:22s} {r['clock'].fmt(r['f0']) + '-' + r['clock'].fmt(r['f1'])[:8]:19s} {r['dur']:5.0f} "
              f"{hdg_label(r['heading']):>4s} {cols} {fb:>7s} {qo:>16s}")

    groups = {}
    for r in rows:
        if r["kind"] == "ground" and r["stt"]:
            groups.setdefault(hdg_label(r["heading"]), []).append(r)
    rec = {}
    for g, rs in sorted(groups.items()):
        per = {}
        for an in sorted(anchors):
            v = [r["stt"][an]["bias"] for r in rs if an in r["stt"]]
            if v:
                per[an] = (st.fmean(v), min(v), max(v))
        meds = [v[0] for v in per.values()]
        if not meds:
            continue
        common = st.median(meds)
        flags, worst = [], 0.0
        for an, v in per.items():
            others = [w[0] for k, w in per.items() if k != an]
            if others:
                dev = v[0] - st.median(others)
                worst = max(worst, abs(dev))
                if abs(dev) * 100 > a.flag:
                    flags.append(f"A{an} {100 * dev:+.1f} cm vs others")
        fb = {kind: [f"{r['name']} {100 * r['free'][2]:+.1f}" for r in rows if r["free"] and r["kind"] == kind and hdg_label(r["heading"]) == g]
              for kind in ("ground", "landed", "ground?", "hover")}
        rec[g] = (-common, flags, fb)
        print(f"\n  heading {g}: {len(rs)} placement(s) at the mark, {sum(r['dur'] for r in rs):.0f} s | per-anchor bias (mean of placements, min..max): "
              + "  ".join(f"A{an} {100 * v[0]:+.1f} ({100 * v[1]:+.0f}..{100 * v[2]:+.0f})" for an, v in per.items())
              + f"\n     median {100 * common:+.1f} cm -> --range-bias {-common:+.2f} m"
              + "\n     free-solve common b (cm): " + " | ".join(f"{kind}: " + ", ".join(v) for kind, v in fb.items() if v)
              + ("\n     FLAG: " + "; ".join(flags) + " (anchor survey, e.g. A2 height, multipath, or antenna pattern/heading)" if flags else
                 f"\n     anchors agree within {a.flag:.0f} cm (largest deviation from the other anchors {100 * worst:.1f} cm)"))
    want = hdg_label(a.fly_heading)
    tagid = files[0]["info"].get("id", "?")
    if want in rec:
        v, flags, _ = rec[want]
        print(f"\nRECOMMEND tag {tagid}: --range-bias {v:+.2f} (from ground at the mark, heading {want} = flight heading)"
              + ("; anchors do NOT all agree, see FLAG" if flags else "; anchors agree"))
    elif rec:
        g, (v, flags, _) = next(iter(rec.items()))
        print(f"\nRECOMMEND tag {tagid}: no at-mark ground data with heading {want}; heading {g} gives --range-bias {v:+.2f}")
    else:
        print("\nRECOMMEND: no at-mark ground placement found")


if __name__ == "__main__":
    main()

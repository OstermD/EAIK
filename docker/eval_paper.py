"""Reproduce the EAIK paper evaluation (RA-L 2025) headless and single-threaded:

 1. Correctness on the paper robots (UR5, Puma, Spherical, 3-Parallel, IRB 6640, Panda with
    joint 4 locked): N_POSES random joint configurations -> FK -> EAIK IK; for every returned
    analytical (non-LS) solution the FK residual ||FK(q_sol) - T||_F; number of solutions;
    whether the ground-truth configuration is among the returned solutions.
 2. Computation time per IK call (EAIK, all solutions) vs. the numerical Gauss-Newton (GN) and
    Levenberg-Marquardt (LM) solvers of the Python Robotics Toolbox (one solution per pose),
    as in Fig. "Computation times" of the paper.
 3. N_RANDOM_ROBOTS random analytically solvable 6R manipulators (spherical wrist and three
    parallel axes, random axis directions / offsets): derivation + IK per robot, residuals, and
    GN / LM on the same robot/pose.
Writes /results/*.csv and /results/summary.json. Exit code 0 iff all EAIK checks pass.
"""
import json, os, sys, time, platform, subprocess
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from robots import ROBOTS
from eaik.IK_HP import HPRobot
from eaik.IK_URDF import UrdfRobot
import roboticstoolbox as rtb
from roboticstoolbox import ET, ETS

N_POSES = int(os.environ.get("N_POSES", 5000))
N_BASELINE = int(os.environ.get("N_BASELINE", 1000))
N_RANDOM = int(os.environ.get("N_RANDOM_ROBOTS", 10000))
N_RANDOM_BASELINE = int(os.environ.get("N_RANDOM_BASELINE", 1000))
SEED = int(os.environ.get("SEED", 0))
OUT = os.environ.get("RESULTS", "/results")
URDF_DIR = os.environ.get("URDF_DIR", "/tmp/urdf")
TOL = 1e-6
IKFAST_DIR = os.environ.get("IKFAST_DIR", "/opt/ikfast")
IKFAST_NAMES = {"UR5": "ur5", "Spherical": "spherical_bot", "IRB6640": "IRB_6640", "3-Parallel": "three_parallel_bot"}
IKFAST_REPS = int(os.environ.get("IKFAST_REPS", 10))
os.makedirs(OUT, exist_ok=True)
rng = np.random.default_rng(SEED)


def load():
    return open("/proc/loadavg").read().split()[:3]


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def rot_z_to(h):
    """Rotation matrix whose z column is h."""
    h = h / np.linalg.norm(h)
    a = np.array([1.0, 0, 0]) if abs(h[0]) < 0.9 else np.array([0, 1.0, 0])
    x = np.cross(a, h); x /= np.linalg.norm(x)
    y = np.cross(h, x)
    return np.column_stack([x, y, h])


def ets_from_hp(H, P):
    """Robotics-Toolbox ETS equal to T = Tr(p0) R(h1,q1) Tr(p1) ... R(hn,qn) Tr(pn)."""
    e = []
    for h, p in zip(H, P[:-1]):
        if np.linalg.norm(p) > 0:
            e.append(ET.SE3(np.block([[np.eye(3), p[:, None]], [np.zeros((1, 3)), np.ones((1, 1))]])))
        ax = np.argmax(np.abs(h))
        if abs(abs(h[ax]) - 1) < 1e-12:
            flip = h[ax] < 0
            e.append([ET.Rx, ET.Ry, ET.Rz][ax](flip=flip))
        else:
            R = rot_z_to(h)
            T = np.eye(4); T[:3, :3] = R
            Ti = np.eye(4); Ti[:3, :3] = R.T
            e += [ET.SE3(T), ET.Rz(), ET.SE3(Ti)]
    if np.linalg.norm(P[-1]) > 0:
        e.append(ET.SE3(np.block([[np.eye(3), P[-1][:, None]], [np.zeros((1, 3)), np.ones((1, 1))]])))
    return ETS(e)


def locked(H, P, lock):
    """Remove a locked joint (angle q) from an H/P chain -> equivalent (n-1)R chain."""
    i, q = lock
    assert q == 0.0
    H2 = np.delete(H, i, axis=0)
    P2 = np.vstack([P[:i], (P[i] + P[i + 1])[None], P[i + 2:]])
    return H2, P2


def eaik_eval(bot, Ts, Qgt=None):
    """Time EAIK IK per pose (single thread, all solutions) and check every returned solution.
    A solution is 'valid' if ||FK(q) - T||_F < TOL (independent of EAIK's is_LS flag, which is
    set for all candidates of some kinematic families even when they are exact)."""
    times = np.empty(len(Ts))
    sols = []
    for k, T in enumerate(Ts):
        t0 = time.perf_counter_ns()
        s = bot.IK(T)
        times[k] = (time.perf_counter_ns() - t0) * 1e-3
        sols.append(s)
    r = dict(n_sol=[], n_flag_exact=[], n_valid=[], max_res_flag_exact=[], max_res_valid=[], gt_found=[])
    for k, (T, s) in enumerate(zip(Ts, sols)):
        Q = [np.asarray(q) for q in s.Q]
        res = np.array([np.linalg.norm(bot.fwdKin(q) - T) for q in Q])
        flag = ~np.asarray(s.is_LS, bool) if len(Q) else np.zeros(0, bool)
        valid = res < TOL
        r["n_sol"].append(len(Q)); r["n_flag_exact"].append(int(flag.sum())); r["n_valid"].append(int(valid.sum()))
        r["max_res_flag_exact"].append(res[flag].max() if flag.any() else 0.0)
        r["max_res_valid"].append(res[valid].max() if valid.any() else np.inf)
        if Qgt is not None:
            r["gt_found"].append(any(np.max(np.abs(wrap(q - Qgt[k]))) < 1e-5 for q, v in zip(Q, valid) if v))
    return times, {k: np.array(v) for k, v in r.items()}


def ikfast_eval(name, bot, Ts, Qgt, reps):
    """Run the pre-generated IK-Geo IKFast solver (if compiled) on the same poses."""
    exe = os.path.join(IKFAST_DIR, IKFAST_NAMES.get(name, "-"))
    if not os.path.exists(exe):
        return None
    pin, pout = f"/tmp/ikfast_{name}_in.txt", f"/tmp/ikfast_{name}_out.txt"
    np.savetxt(pin, np.array([T[:3, :].reshape(-1) for T in Ts]), fmt="%.17g")
    subprocess.run([exe, pin, pout, str(reps)], check=True, timeout=3600)
    t, nsol, nvalid, gt = [], [], [], []
    for k, line in enumerate(open(pout)):
        v = line.split(); t.append(float(v[0])); n = int(v[1]); nsol.append(n)
        Q = np.array(v[2:], float).reshape(n, -1) if n else np.zeros((0, 6))
        res = np.array([np.linalg.norm(bot.fwdKin(q) - Ts[k]) for q in Q])
        nvalid.append(int((res < TOL).sum()))
        gt.append(any(np.max(np.abs(wrap(q - Qgt[k]))) < 1e-5 for q, rr in zip(Q, res) if rr < TOL))
    return np.array(t), np.array(nsol), np.array(nvalid), np.array(gt)


def baseline(ets, Ts, method):
    times, succ, res = np.empty(len(Ts)), np.zeros(len(Ts), bool), np.empty(len(Ts))
    f = ets.ik_GN if method == "GN" else ets.ik_LM
    for k, T in enumerate(Ts):
        t0 = time.perf_counter_ns()
        q, ok, *_ = f(T, tol=TOL * 1e-3, joint_limits=False)
        times[k] = (time.perf_counter_ns() - t0) * 1e-3
        succ[k] = bool(ok)
        res[k] = np.linalg.norm(ets.eval(q) - T)
    return times, succ, res


def stats(t):
    return dict(mean=float(np.mean(t)), median=float(np.median(t)), p05=float(np.percentile(t, 5)),
                p95=float(np.percentile(t, 95)))


summary = dict(host=dict(platform=platform.platform(), cpu=subprocess.getoutput(
    "grep -m1 'model name' /proc/cpuinfo | cut -d: -f2").strip(), nproc=os.cpu_count(),
    loadavg_start=load()), params=dict(N_POSES=N_POSES, N_BASELINE=N_BASELINE, N_RANDOM=N_RANDOM,
    N_RANDOM_BASELINE=N_RANDOM_BASELINE, SEED=SEED, rtb=rtb.__version__))
all_ok = True

# ---------------------------------------------------------------- 1+2: paper robots
print(f"\n=== Paper robots: {N_POSES} random poses each (EAIK), {N_BASELINE} for GN/LM; load {load()}")
print("columns: EAIK mean/median us per call (all solutions) | #returned | #flagged exact (is_LS=False) | "
      "#valid (res<1e-6) | max residual of valid sols | % poses with >=1 valid | % poses whose ground truth q is "
      "among the valid sols | IKFast us, #valid, gt% | GN us, success% | LM us, success%")
rows = []
for name, (H, P, lock) in ROBOTS.items():
    bot = HPRobot(H, P, [lock] if lock else None)
    n = len(H)
    Q = rng.uniform(-np.pi, np.pi, (N_POSES, n))
    if lock:
        Q[:, lock[0]] = lock[1]
    Ts = [bot.fwdKin(q) for q in Q]
    for T in Ts[:50]:  # warm-up
        bot.IK(T)
    t, r = eaik_eval(bot, Ts, Q)
    # URDF path: same robot loaded from a generated URDF must give the same FK and valid IK
    urdf_name = {"Puma": "Puma560", "Panda": "panda", "UR5": "ur5", "Spherical": "spherical",
                 "3-Parallel": "3parallel", "IRB6640": "irb6640"}[name]
    ubot = UrdfRobot(os.path.join(URDF_DIR, urdf_name + ".urdf"), [lock] if lock else [])
    # (URDF loader drops the tool offset P[n]; compare FK on the wrist flange position only if P[n] != 0)
    ufk = max(np.linalg.norm(ubot.fwdKin(q)[:3, :3] - T[:3, :3]) for q, T in zip(Q[:200], Ts[:200]))
    uTs = [ubot.fwdKin(q) for q in Q[:1000]]
    _, ur = eaik_eval(ubot, uTs, Q[:1000])
    # IKFast (pre-generated by the IK-Geo authors) on the first N_BASELINE poses
    ikf = ikfast_eval(name, bot, Ts[:N_BASELINE], Q[:N_BASELINE], IKFAST_REPS)
    # numerical baselines on the same kinematics (locked joint removed)
    Hb, Pb = locked(H, P, lock) if lock else (H, P)
    ets = ets_from_hp(Hb, Pb)
    qb = np.delete(Q[0], lock[0]) if lock else Q[0]
    assert np.linalg.norm(ets.eval(qb) - Ts[0]) < 1e-9, "ETS / EAIK FK mismatch"
    gt_, gs, gr = baseline(ets, Ts[:N_BASELINE], "GN")
    lt, ls_, lr = baseline(ets, Ts[:N_BASELINE], "LM")
    ok = bool((r["n_valid"] > 0).mean() >= 0.99 and r["gt_found"].mean() >= 0.99
              and np.all(r["max_res_flag_exact"] < TOL) and ufk < 1e-9 and ur["gt_found"].mean() >= 0.99)
    all_ok &= ok
    fam = bot.getKinematicFamily()
    ikf_s = (f"{np.mean(ikf[0]):8.2f} {ikf[2].mean():4.2f} {ikf[3].mean()*100:5.1f}%" if ikf is not None
             else f"{'n/a':>8s} {'':4s} {'':6s}")
    print(f"{name:10s} {fam:42s} {np.mean(t):6.2f}/{np.median(t):6.2f} {r['n_sol'].mean():5.2f} "
          f"{r['n_flag_exact'].mean():5.2f} {r['n_valid'].mean():5.2f} {r['max_res_valid'][np.isfinite(r['max_res_valid'])].max():8.1e} "
          f"{(r['n_valid']>0).mean()*100:6.2f}% {r['gt_found'].mean()*100:6.2f}% | {ikf_s} | "
          f"{np.mean(gt_):7.1f} {gs.mean()*100:5.1f}% | {np.mean(lt):6.1f} {ls_.mean()*100:5.1f}%  {'OK' if ok else 'FAIL'}")
    row = dict(robot=name, family=fam, eaik_us=stats(t), n_returned_mean=float(r["n_sol"].mean()),
               n_flag_exact_mean=float(r["n_flag_exact"].mean()), n_valid_mean=float(r["n_valid"].mean()),
               n_valid_max=int(r["n_valid"].max()), frac_with_valid=float((r["n_valid"] > 0).mean()),
               gt_found=float(r["gt_found"].mean()),
               max_residual_valid=float(r["max_res_valid"][np.isfinite(r["max_res_valid"])].max()),
               max_residual_flag_exact=float(r["max_res_flag_exact"].max()),
               urdf_rot_diff=float(ufk), urdf_gt_found=float(ur["gt_found"].mean()),
               GN_us=stats(gt_), GN_success=float(gs.mean()),
               GN_max_res_success=float(gr[gs].max()) if gs.any() else None,
               LM_us=stats(lt), LM_success=float(ls_.mean()),
               LM_max_res_success=float(lr[ls_].max()) if ls_.any() else None, ok=ok)
    cols = [t[:N_BASELINE], gt_, lt]
    if ikf is not None:
        row.update(IKFast_us=stats(ikf[0]), IKFast_n_returned_mean=float(ikf[1].mean()),
                   IKFast_n_valid_mean=float(ikf[2].mean()), IKFast_frac_with_valid=float((ikf[2] > 0).mean()),
                   IKFast_gt_found=float(ikf[3].mean()), IKFast_reps=IKFAST_REPS)
        cols.append(ikf[0])
    rows.append(row)
    np.savetxt(os.path.join(OUT, f"times_{name}.csv"), np.column_stack(cols), delimiter=",",
               header="eaik_us,gn_us,lm_us" + (",ikfast_us" if ikf is not None else ""), comments="")
summary["paper_robots"] = rows

# batched API (multithreaded, informative only; container is limited to --cpus=3)
H, P, _ = ROBOTS["UR5"]
bot = HPRobot(H, P)
Ts = np.array([bot.fwdKin(q) for q in rng.uniform(-np.pi, np.pi, (N_POSES, 6))])
bt = {}
for nt in (1, 3):
    t0 = time.perf_counter(); bot.IK_batched(Ts, num_worker_threads=nt); bt[nt] = (time.perf_counter() - t0) * 1e6 / len(Ts)
print(f"\nUR5 IK_batched: {bt[1]:.2f} us/pose with 1 thread, {bt[3]:.2f} us/pose with 3 threads")
summary["ur5_batched_us_per_pose"] = bt

# ---------------------------------------------------------------- 3: random robots
def rand_unit():
    v = rng.normal(size=3); return v / np.linalg.norm(v)


def random_robot(kind, antiparallel=False):
    H = np.array([rand_unit() for _ in range(6)])
    P = rng.uniform(-1, 1, (7, 3))
    if kind == "spherical":   # axes 4,5,6 intersect
        P[4] = 0; P[5] = 0
    else:                     # axes 2,3,4 parallel ("3-Parallel")
        h = rand_unit(); H[1] = h; H[2] = h; H[3] = h
        if antiparallel:  # same lines, but some axis directions flipped (h2 = -h3 etc.)
            sgn = [1, 1]
            while sgn == [1, 1]:
                sgn = list(rng.choice([-1, 1], 2))
            H[2] *= sgn[0]; H[3] *= sgn[1]
    return H, P


print(f"\n=== {N_RANDOM} random 6R robots (half spherical wrist, half 3 parallel axes); load {load()}")
t_derive, t_ik, nsol, mres, fams, known = (np.empty(N_RANDOM), np.empty(N_RANDOM), np.empty(N_RANDOM, int),
                                           np.empty(N_RANDOM), {}, 0)
gt_found = np.zeros(N_RANDOM, bool)
nret, nflag = np.zeros(N_RANDOM, int), np.zeros(N_RANDOM, int)
robots = [random_robot("spherical" if i % 2 == 0 else "parallel") for i in range(N_RANDOM)]
Qs = rng.uniform(-np.pi, np.pi, (N_RANDOM, 6))
poses = []
for i, ((H, P), q) in enumerate(zip(robots, Qs)):
    t0 = time.perf_counter_ns()
    b = HPRobot(H, P)
    t1 = time.perf_counter_ns()
    T = b.fwdKin(q)
    t2 = time.perf_counter_ns()
    s = b.IK(T)
    t3 = time.perf_counter_ns()
    t_derive[i] = (t1 - t0) * 1e-3; t_ik[i] = (t3 - t2) * 1e-3
    known += b.hasKnownDecomposition()
    f = b.getKinematicFamily(); fams[f] = fams.get(f, 0) + 1
    res = [(np.asarray(x), np.linalg.norm(b.fwdKin(x) - T)) for x in s.Q]
    ex = [(x, e) for x, e in res if e < TOL]
    nsol[i] = len(ex)
    nret[i] = len(res)
    nflag[i] = int(np.sum(~np.asarray(s.is_LS, bool)))
    mres[i] = max((e for _, e in ex), default=np.inf)
    gt_found[i] = any(np.max(np.abs(wrap(x - q))) < 1e-5 for x, _ in ex)
    poses.append(T)
tot = t_derive + t_ik
print(f"known decomposition: {known}/{N_RANDOM}; families: {fams}")
print(f"EAIK derivation+IK per robot: mean {tot.mean():.2f} us (derivation {t_derive.mean():.2f} + IK {t_ik.mean():.2f}); "
      f"total batch {tot.sum()/1e6:.3f} s")
fin = mres[np.isfinite(mres)]
print(f"EAIK: robots with >=1 valid solution (res<1e-6) {np.mean(nsol>0)*100:.2f}%; ground truth among valid solutions "
      f"{gt_found.mean()*100:.2f}%; mean #returned {nret.mean():.2f}, #flagged exact {nflag.mean():.2f}, #valid {nsol.mean():.2f} "
      f"(max {nsol.max()}); max residual of valid sols: median {np.median(fin):.1e}, max {fin.max():.1e}")
for fam_kind, sel in (("spherical", slice(0, None, 2)), ("3-parallel", slice(1, None, 2))):
    print(f"   {fam_kind:10s}: >=1 valid {np.mean(nsol[sel]>0)*100:.2f}%, gt found {gt_found[sel].mean()*100:.2f}%, "
          f"IK {t_ik[sel].mean():.2f} us, #valid {nsol[sel].mean():.2f}")
idx = np.arange(min(N_RANDOM_BASELINE, N_RANDOM))
rb = {}
for m in ("GN", "LM"):
    tt, ss, rr = np.empty(len(idx)), np.zeros(len(idx), bool), np.empty(len(idx))
    for j, i in enumerate(idx):
        ets = ets_from_hp(*robots[i])
        a, b_, c = baseline(ets, [poses[i]], m)
        tt[j], ss[j], rr[j] = a[0], b_[0], c[0]
    rb[m] = dict(us=stats(tt), success=float(ss.mean()), total_s_extrapolated=float(tt.mean() * N_RANDOM / 1e6))
    print(f"{m} on first {len(idx)} random robots: mean {tt.mean():.1f} us/robot (median {np.median(tt):.1f}), "
          f"success {ss.mean()*100:.1f}%; extrapolated batch of {N_RANDOM}: {tt.mean()*N_RANDOM/1e6:.2f} s")
# extra robustness check (not in the paper): 3 parallel axes with flipped (anti-parallel) directions
n_ap = min(1000, N_RANDOM); ap_ok = 0
for i in range(n_ap):
    H, P = random_robot("parallel", antiparallel=True)
    b = HPRobot(H, P); q = rng.uniform(-np.pi, np.pi, 6); T = b.fwdKin(q)
    ap_ok += any(np.linalg.norm(b.fwdKin(x) - T) < TOL for x in b.IK(T).Q)
print(f"[extra] 3-parallel robots with anti-parallel axis directions: >=1 valid solution for {ap_ok}/{n_ap} "
      f"({ap_ok/n_ap*100:.1f}%) (family still detected as parallel)")
summary["antiparallel_3parallel_frac_valid"] = ap_ok / n_ap
rand_ok = bool(known == N_RANDOM and np.mean(nsol > 0) > 0.99 and gt_found.mean() > 0.99)
all_ok &= rand_ok
summary["random_robots"] = dict(n=N_RANDOM, known_decomposition=int(known), families=fams,
                                eaik_total_us=stats(tot), eaik_derivation_us=stats(t_derive), eaik_ik_us=stats(t_ik),
                                eaik_batch_total_s=float(tot.sum() / 1e6), frac_with_exact=float(np.mean(nsol > 0)),
                                gt_found=float(gt_found.mean()), n_solutions_mean=float(nsol.mean()),
                                n_returned_mean=float(nret.mean()), n_flag_exact_mean=float(nflag.mean()),
                                residual_valid_max=float(fin.max()),
                                baseline=rb, ok=rand_ok)
summary["host"]["loadavg_end"] = load()
summary["all_ok"] = bool(all_ok)
json.dump(summary, open(os.path.join(OUT, "summary.json"), "w"), indent=1)
print(f"\nload average at end: {load()}")
print(f"[eval] {'PASS' if all_ok else 'FAIL'}")
sys.exit(0 if all_ok else 1)

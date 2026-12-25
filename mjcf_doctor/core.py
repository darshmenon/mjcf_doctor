"""Lint a compiled MuJoCo model for physics setups that make pick-and-place results untrustworthy. Read-only.

Starting thresholds, not derived from hardware. Needs the `mujoco` package (python3.12 on this machine).
"""
import math
from dataclasses import dataclass

import mujoco

ERROR, WARN, INFO = "ERROR", "WARN", "INFO"
DT_MAX, MIN_MASS, MIN_FRICTION, TILT_WARN_DEG = 0.005, 1e-3, 0.3, 20.0


@dataclass
class Finding:
    level: str
    code: str
    msg: str

    def __str__(self):
        return f"{self.level:5} [{self.code}] {self.msg}"


HINTS = {
    "TIMESTEP_LARGE": "Large steps make contacts bounce and slip; try 0.002 or less for grasping.",
    "NO_MASS": "A free body this light behaves erratically; give it a real mass or density.",
    "LOW_FRICTION": "Contact geoms slip easily; a grasped object can slide out. Raise sliding friction on pads and object.",
    "STIFF_CONTACT": "solref time constant below 2x timestep is unstable; raise it or lower the timestep.",
    "EASY_TIP": "Object tips at a small tilt; a release or a bump can topple it. Check geometry and release height.",
    "NO_FREE_BODY": "No free body found: nothing to grasp, or the object is welded.",
    "ARTICULATED_BASE": "a free body with links attached (a robot base) is held up by its legs or arms, so a tipping tilt of its box does not apply; check the stance and gains instead.",
    "ACT_RANGE_EXCEEDS_JOINT": "A position actuator can be commanded past its joint limit; the joint will press on its stop. Narrow ctrlrange to the joint range.",
    "ACT_NO_CTRLRANGE": "A position actuator with no ctrlrange accepts any target; set ctrllimited and ctrlrange from the joint range.",
    "JOINT_RANGE_UNUSED": "A joint has a range but limited is false, so the range is ignored; set limited=\"true\" (or compiler autolimits).",
    "INIT_PENETRATION": "Bodies overlap at the initial pose, which pushes them apart violently on the first steps; move them apart.",
    "MASS_RATIO": "Large mass ratios between parent and child make the solver converge slowly and jitter; check mass and inertia.",
    "LOW_CONDIM": "A grasp geom with condim 1 has no tangential friction at all; use condim 3 or more.",
    "BAD_INERTIA": "Explicit <inertial> values that are not a physical inertia (non-positive or breaking the triangle inequality) are rejected by the MuJoCo compiler; recompute them from the mesh or use inertiafromgeom.",
    "THIN_TIP_INFO": "Critical tilt of each free object, for reference.",
}


def xml_inertia_checks(path):
    """Check explicit <inertial> elements in the XML text itself (this file only, not <include>d ones).
    MuJoCo rejects bad inertia at compile time, so this matters for files that do not compile yet: it names the body."""
    import xml.etree.ElementTree as ET
    import numpy as np
    out = []
    try:
        root = ET.parse(path).getroot()
    except (ET.ParseError, OSError):
        return out

    def walk(el, bname):
        for ch in el:
            n = ch.get("name") or bname if ch.tag == "body" else bname
            if ch.tag == "inertial":
                out.extend(_inertial_findings(ch, ch.get("mass"), n or "worldbody", np))
            walk(ch, n)
    walk(root, None)
    return out


def _inertial_findings(el, mass, name, np):
    fs = []
    try:
        if mass is not None and float(mass) <= 0:
            fs.append(Finding(ERROR, "BAD_INERTIA", f"{name} inertial mass {mass} is not positive"))
        if el.get("diaginertia"):
            ev = np.array([float(x) for x in el.get("diaginertia").split()])
        elif el.get("fullinertia"):
            xx, yy, zz, xy, xz, yz = (float(x) for x in el.get("fullinertia").split())
            ev = np.linalg.eigvalsh(np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]))
        else:
            return fs
    except ValueError:
        return fs
    if len(ev) != 3:
        return fs
    a, b, c = sorted(ev)
    if a <= 0:
        fs.append(Finding(ERROR, "BAD_INERTIA", f"{name} inertia is not positive definite (smallest principal moment {a:.3g})"))
    elif a + b < c * (1 - 1e-9):
        fs.append(Finding(ERROR, "BAD_INERTIA", f"{name} inertia breaks the triangle inequality ({a:.3g} + {b:.3g} < {c:.3g})"))
    return fs


def lint(path):
    pre = xml_inertia_checks(path)
    try:
        m = mujoco.MjModel.from_xml_path(path)
    except Exception:
        if pre:   # the model does not compile, and the XML shows why
            return pre
        raise
    out = list(pre)
    if m.opt.timestep > DT_MAX:
        out.append(Finding(WARN, "TIMESTEP_LARGE", f"timestep {m.opt.timestep} s > {DT_MAX}"))
    free = [b for b in range(m.nbody) if m.body_dofnum[b] == 6 and m.body_jntnum[b] == 1]
    if not free:
        out.append(Finding(INFO, "NO_FREE_BODY", "no free-joint body"))
    for b in free:
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or f"body{b}"
        if m.body_mass[b] < MIN_MASS:
            out.append(Finding(ERROR, "NO_MASS", f"{name} mass {m.body_mass[b]:.2g} kg"))
        articulated = m.body_subtreemass[b] > m.body_mass[b] + 1e-9   # something is attached below the free body
        if articulated:
            out.append(Finding(INFO, "ARTICULATED_BASE", f"{name} carries attached links; critical tilt not computed"))
        for g in range(m.ngeom):
            if m.geom_bodyid[g] != b:
                continue
            s = m.geom_size[g]
            t = m.geom_type[g]
            if t == mujoco.mjtGeom.mjGEOM_CYLINDER:
                r, h = s[0], s[1]
            elif t == mujoco.mjtGeom.mjGEOM_BOX:
                r, h = min(s[0], s[1]), s[2]
            else:
                continue
            if not articulated:
                tilt = math.degrees(math.atan2(r, h))   # tilt about the base edge at which the centre passes over it
                out.append(Finding(INFO, "THIN_TIP_INFO", f"{name} critical tilt {tilt:.0f} deg"))
                if tilt < TILT_WARN_DEG:
                    out.append(Finding(WARN, "EASY_TIP", f"{name} critical tilt {tilt:.0f} deg < {TILT_WARN_DEG}"))
            if m.geom_friction[g][0] < MIN_FRICTION:
                out.append(Finding(WARN, "LOW_FRICTION", f"{name} sliding friction {m.geom_friction[g][0]:.2f}"))
    stiff = []
    for g in range(m.ngeom):
        tc = m.geom_solref[g][0]
        if 0 < tc < 2 * m.opt.timestep and m.geom_contype[g]:
            stiff.append((mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or f"geom{g}", tc))
    if stiff:   # one finding for the whole model, not one line per geom (a humanoid gave 39)
        names = ", ".join(n for n, _ in stiff[:3]) + (f" and {len(stiff) - 3} more" if len(stiff) > 3 else "")
        out.append(Finding(WARN, "STIFF_CONTACT", f"{len(stiff)} geoms ({names}) have solref timeconst "
                           f"{min(t for _, t in stiff)} < 2*timestep {2 * m.opt.timestep}"))
    out += extra_checks(m)
    return out


MASS_RATIO_MAX = 100.0


def extra_checks(m):
    """Joint/actuator range consistency, initial penetration, parent-child mass ratio, condim of free-body geoms."""
    out = []
    nm = lambda t, i, d: mujoco.mj_id2name(m, t, i) or f"{d}{i}"
    for j in range(m.njnt):
        if int(m.jnt_type[j]) in (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE)) and not m.jnt_limited[j] \
                and m.jnt_range[j][0] != m.jnt_range[j][1]:
            out.append(Finding(WARN, "JOINT_RANGE_UNUSED", f"joint {nm(mujoco.mjtObj.mjOBJ_JOINT, j, 'jnt')} has range "
                               f"{m.jnt_range[j][0]:.3g}..{m.jnt_range[j][1]:.3g} but limited is false"))
    for a in range(m.nu):
        if m.actuator_trntype[a] != mujoco.mjtTrn.mjTRN_JOINT:
            continue
        # position actuator: gain +kp, bias -kp * q
        is_pos = m.actuator_biastype[a] == mujoco.mjtBias.mjBIAS_AFFINE and m.actuator_gainprm[a][0] > 0 \
            and abs(m.actuator_biasprm[a][1] + m.actuator_gainprm[a][0]) < 1e-9
        if not is_pos:
            continue
        j = m.actuator_trnid[a][0]
        name = nm(mujoco.mjtObj.mjOBJ_ACTUATOR, a, "act")
        if not m.actuator_ctrllimited[a]:
            out.append(Finding(WARN, "ACT_NO_CTRLRANGE", f"position actuator {name} has no ctrlrange"))
        elif m.jnt_limited[j]:
            lo, hi = m.actuator_ctrlrange[a]
            jl, jh = m.jnt_range[j]
            if lo < jl - 1e-6 or hi > jh + 1e-6:
                out.append(Finding(WARN, "ACT_RANGE_EXCEEDS_JOINT", f"actuator {name} ctrlrange {lo:.3g}..{hi:.3g} "
                                   f"exceeds joint range {jl:.3g}..{jh:.3g}"))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    deep = [c for c in d.contact[:d.ncon] if c.dist < -0.005
            and m.geom_bodyid[c.geom1] != m.geom_bodyid[c.geom2]]
    if deep:
        worst = min(deep, key=lambda c: c.dist)
        g1, g2 = (nm(mujoco.mjtObj.mjOBJ_GEOM, g, "geom") for g in (worst.geom1, worst.geom2))
        out.append(Finding(WARN, "INIT_PENETRATION", f"{len(deep)} contacts overlap by more than 5 mm at the initial pose "
                           f"(worst {-worst.dist * 1000:.1f} mm between {g1} and {g2})"))
    for b in range(1, m.nbody):
        p = m.body_parentid[b]
        if p > 0 and m.body_mass[b] > 1e-9 and m.body_mass[p] > 1e-9:
            r = max(m.body_mass[b], m.body_mass[p]) / min(m.body_mass[b], m.body_mass[p])
            if r > MASS_RATIO_MAX:
                out.append(Finding(WARN, "MASS_RATIO", f"{nm(mujoco.mjtObj.mjOBJ_BODY, p, 'body')} and its child "
                                   f"{nm(mujoco.mjtObj.mjOBJ_BODY, b, 'body')} differ in mass by {r:.0f}x"))
    for g in range(m.ngeom):
        b = m.geom_bodyid[g]
        if m.geom_contype[g] and m.geom_condim[g] == 1 and m.body_dofnum[b] == 6 and m.body_jntnum[b] == 1:
            out.append(Finding(WARN, "LOW_CONDIM", f"geom {nm(mujoco.mjtObj.mjOBJ_GEOM, g, 'geom')} on a free body has condim 1"))
    return out


def envelope_json(fs):
    """Shared doctor schema (ros2-doctor-tools/docs/json_schema.md)."""
    from . import _doctor_json as dj
    return dj.envelope("mjcf_doctor", dj.pkg_version("mjcf_doctor"), [(f.level, f.code, f.msg) for f in fs])


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(prog="mjcf_doctor")
    ap.add_argument("model")
    ap.add_argument("--json", action="store_true", help="print findings as a JSON list")
    ap.add_argument("--json-envelope", action="store_true",
                    help="print the shared doctor JSON object (schema_version, tool, status, exit_code, findings) instead of the list")
    a = ap.parse_args(argv)
    fs = lint(a.model)
    if a.json_envelope:
        import json
        print(json.dumps(envelope_json(fs), indent=1))
        return 1 if any(f.level == ERROR for f in fs) else 0
    if a.json:
        import json
        print(json.dumps([dict(level=f.level, code=f.code, msg=f.msg) for f in fs], indent=1))
        return 1 if any(f.level == ERROR for f in fs) else 0
    for f in fs:
        print(f"{f}" + (f"  -> {HINTS[f.code]}" if f.level != INFO else ""))
    return 1 if any(f.level == ERROR for f in fs) else 0

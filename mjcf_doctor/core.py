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
    "THIN_TIP_INFO": "Critical tilt of each free object, for reference.",
}


def lint(path):
    m = mujoco.MjModel.from_xml_path(path)
    out = []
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
    return out


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(prog="mjcf_doctor")
    ap.add_argument("model")
    a = ap.parse_args(argv)
    fs = lint(a.model)
    for f in fs:
        print(f"{f}" + (f"  -> {HINTS[f.code]}" if f.level != INFO else ""))
    return 1 if any(f.level == ERROR for f in fs) else 0

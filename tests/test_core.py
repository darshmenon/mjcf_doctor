"""Synthetic models written by the author; they check the lint logic only."""
from mjcf_doctor.core import lint

XML = """<mujoco><option timestep="{dt}"/><worldbody><geom type="plane" size="1 1 .1"/>
<body pos="0 0 .1"><freejoint/><geom type="cylinder" size="{r} {h}" mass="{m}" friction="{f} .005 .0001"/></body></worldbody></mujoco>"""


def codes(tmp_path, **kw):
    p = tmp_path / "m.xml"
    p.write_text(XML.format(**{**dict(dt=0.002, r=0.025, h=0.05, m=0.1, f=1.0), **kw}))
    return {f.code for f in lint(str(p))}


def test_good_model(tmp_path):
    assert codes(tmp_path) == {"THIN_TIP_INFO"}


def test_bad_model(tmp_path):
    c = codes(tmp_path, dt=0.01, r=0.01, h=0.1, m=0.0001, f=0.1)
    assert {"TIMESTEP_LARGE", "NO_MASS", "LOW_FRICTION", "EASY_TIP"} <= c

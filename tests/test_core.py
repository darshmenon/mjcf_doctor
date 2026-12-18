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


def test_stiff_contacts_are_one_finding(tmp_path):
    xml = ("<mujoco><option timestep=\"0.001\"/><worldbody><geom type=\"plane\" size=\"1 1 .1\"/>"
           + "".join(f"<body pos=\"0 0 {.2 * i + .2}\"><freejoint/><geom type=\"sphere\" size=\".05\" solref=\"0.001 1\"/></body>" for i in range(5))
           + "</worldbody></mujoco>")
    p = tmp_path / "s.xml"; p.write_text(xml)
    stiff = [f for f in lint(str(p)) if f.code == "STIFF_CONTACT"]
    assert len(stiff) == 1 and "5 geoms" in stiff[0].msg


def test_robot_base_has_no_tip_finding(tmp_path):
    xml = ("<mujoco><option timestep=\"0.002\"/><worldbody><geom type=\"plane\" size=\"1 1 .1\"/>"
           "<body name=\"base\" pos=\"0 0 .3\"><freejoint/><geom type=\"box\" size=\".19 .065 .054\" mass=\"5\"/>"
           "<body pos=\".1 0 0\"><joint axis=\"0 1 0\"/><geom type=\"capsule\" size=\".02\" fromto=\"0 0 0 0 0 -.2\" mass=\"1\"/></body>"
           "</body></worldbody></mujoco>")
    p = tmp_path / "r.xml"; p.write_text(xml)
    c = {f.code for f in lint(str(p))}
    assert "ARTICULATED_BASE" in c and "THIN_TIP_INFO" not in c and "EASY_TIP" not in c

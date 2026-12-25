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


def _lint(tmp_path, body, opt=""):
    p = tmp_path / "x.xml"
    p.write_text(f"<mujoco>{opt}<worldbody><geom type=\"plane\" size=\"1 1 .1\"/>{body}</worldbody></mujoco>")
    return lint(str(p))


def test_actuator_range_and_unused_joint_range(tmp_path):
    xml = ("<mujoco><worldbody><body><joint name=\"a\" range=\"-1 1\" limited=\"true\"/><geom type=\"sphere\" size=\".05\" mass=\"1\"/></body>"
           "<body pos=\"1 0 0\"><joint name=\"b\" range=\"-1 1\" limited=\"false\"/><geom type=\"sphere\" size=\".05\" mass=\"1\"/></body></worldbody>"
           "<actuator><position joint=\"a\" kp=\"10\" ctrllimited=\"true\" ctrlrange=\"-2 2\"/><position joint=\"b\" kp=\"10\"/></actuator></mujoco>")
    p = tmp_path / "a.xml"; p.write_text(xml)
    c = {f.code for f in lint(str(p))}
    assert {"ACT_RANGE_EXCEEDS_JOINT", "ACT_NO_CTRLRANGE", "JOINT_RANGE_UNUSED"} <= c


def test_initial_penetration_and_mass_ratio(tmp_path):
    fs = _lint(tmp_path, "<body pos=\"0 0 .01\"><freejoint/><geom type=\"sphere\" size=\".05\" mass=\"1\" condim=\"1\"/></body>")
    c = {f.code for f in fs}
    assert "INIT_PENETRATION" in c and "LOW_CONDIM" in c
    fs = _lint(tmp_path, "<body pos=\"0 0 1\"><joint/><geom type=\"sphere\" size=\".05\" mass=\"100\"/>"
               "<body pos=\".2 0 0\"><joint/><geom type=\"sphere\" size=\".01\" mass=\".01\"/></body></body>")
    assert "MASS_RATIO" in {f.code for f in fs}


def test_json_output(tmp_path, capsys):
    from mjcf_doctor.core import main
    p = tmp_path / "m.xml"; p.write_text(XML.format(dt=0.002, r=0.025, h=0.05, m=0.1, f=1.0))
    assert main([str(p), "--json"]) == 0
    import json
    assert json.loads(capsys.readouterr().out)[0]["code"] == "THIN_TIP_INFO"


def test_json_envelope_output(tmp_path, capsys):
    import json
    from mjcf_doctor.core import main
    p = tmp_path / "m.xml"; p.write_text(XML.format(dt=0.002, r=0.025, h=0.05, m=0.1, f=1.0))
    assert main([str(p), "--json-envelope"]) == 0
    out = json.loads(capsys.readouterr().out)
    assert out["schema_version"] == 1 and out["tool"] == "mjcf_doctor" and out["status"] == "ok" and out["exit_code"] == 0
    f = out["findings"][0]
    assert f["code"] == "THIN_TIP_INFO" and f["severity"] == "info" and f["message"] and f["evidence"] == {}
    p.write_text(XML.format(dt=0.01, r=0.01, h=0.1, m=0.0001, f=0.1))
    rc = main([str(p), "--json-envelope"])
    bad = json.loads(capsys.readouterr().out)
    assert rc == bad["exit_code"] and bad["status"] in ("warn", "error")
    assert all(x["severity"] in ("info", "warn", "error") for x in bad["findings"])


def test_bad_explicit_inertia_is_named_even_when_model_does_not_compile(tmp_path):
    bad = ("<mujoco><worldbody><body name=\"arm\"><joint type=\"hinge\"/>"
           "<inertial pos=\"0 0 0\" mass=\"1\" diaginertia=\"0.1 0.1 0.5\"/></body></worldbody></mujoco>")
    p = tmp_path / "bad.xml"; p.write_text(bad)
    fs = lint(str(p))
    assert [f.code for f in fs] == ["BAD_INERTIA"] and "arm" in fs[0].msg and "triangle" in fs[0].msg
    full = bad.replace('diaginertia="0.1 0.1 0.5"', 'fullinertia="1 1 1 2 0 0"')
    p.write_text(full)
    assert "positive definite" in lint(str(p))[0].msg


def test_good_explicit_inertia_is_silent(tmp_path):
    p = tmp_path / "ok.xml"
    p.write_text("<mujoco><worldbody><body name=\"b\"><freejoint/><inertial pos=\"0 0 0\" mass=\"1\" diaginertia=\"0.1 0.1 0.15\"/>"
                 "<geom type=\"sphere\" size=\".05\"/></body></worldbody></mujoco>")
    assert "BAD_INERTIA" not in {f.code for f in lint(str(p))}

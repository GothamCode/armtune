import json

from armtune import cli


def test_check_and_demo_run(capsys):
    assert cli.main(["check"]) == 0
    assert cli.main(["demo", "-n", "3"]) == 0
    assert "average miss" in capsys.readouterr().out


def test_calibrate_saves_resumes_and_survives_typos(tmp_path, monkeypatch, capsys):
    s, o = tmp_path / "s.json", tmp_path / "c.h"
    for lines in (["hello", "0 190", "nan 3", "0.5 20.0", "q"], ["0.2 19.5 6.4", "q"]):
        it = iter(lines)
        monkeypatch.setattr("builtins.input", lambda *_: next(it))
        assert cli.main(["calibrate", "--session", str(s), "--out", str(o)]) == 0
    assert len(json.loads(s.read_text())["records"]) == 2
    assert "OFFSET" in o.read_text()

"""deploy_polyscope.py with subprocess.run and the socket faked; no network."""
from __future__ import annotations

import hashlib
import importlib.util
import subprocess
from pathlib import Path

import pytest

_p = Path(__file__).resolve().parents[2] / "scripts" / "deploy_polyscope.py"
_spec = importlib.util.spec_from_file_location("deploy_polyscope", _p)
dp = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(dp)

DATA = b"def armctl_main():\n  pass\n"
SHA = hashlib.sha256(DATA).hexdigest()


def cp(rc=0, out="", err=""):
    return subprocess.CompletedProcess([], rc, out, err)


class FakeRun:
    """Records commands; `replies` maps a substring of the joined command to a result."""

    def __init__(self, replies):
        self.replies, self.calls = replies, []

    def __call__(self, cmd, **kw):
        assert kw["timeout"] == 10 and kw.get("shell") is None
        self.calls.append(cmd)
        line = " ".join(cmd)
        for k, v in self.replies:
            if k in line:
                return v
        return cp()


@pytest.fixture
def src(tmp_path):
    f = tmp_path / "a.script"
    f.write_bytes(DATA)
    return f


def test_parse_program_state():
    assert dp.parse_program_state("PLAYING foo.urp\n") == "PLAYING"
    assert dp.parse_program_state("STOPPED x") == "STOPPED"
    with pytest.raises(dp.DeployError):
        dp.parse_program_state("could not understand")


def test_parse_hash_output():
    assert dp.parse_hash_output("abc  /programs/x\n") == "abc"
    with pytest.raises(dp.DeployError):
        dp.parse_hash_output("")


def test_check_equal_diff_missing(monkeypatch, src):
    args = dp.argparse.Namespace(src=str(src), dest="/programs/armctl_lib.script", dry_run=False)
    f = FakeRun([("sha256sum", cp(0, f"{SHA}  /programs/armctl_lib.script"))])
    monkeypatch.setattr(subprocess, "run", f)
    assert dp.check(args, "root@h") == 0
    assert f.calls[0][:3] == ["ssh", "-o", "ConnectTimeout=10"] and "root@h" in f.calls[0]

    monkeypatch.setattr(subprocess, "run", FakeRun([("sha256sum", cp(0, "0" * 64 + "  f"))]))
    assert dp.check(args, "root@h") == 1

    monkeypatch.setattr(subprocess, "run", FakeRun([("test -e", cp(1))]))
    assert dp.check(args, "root@h") == 2


def test_md5_fallback(monkeypatch, src):
    md5 = hashlib.md5(DATA).hexdigest()
    args = dp.argparse.Namespace(src=str(src), dest="/d", dry_run=False)
    monkeypatch.setattr(
        subprocess, "run", FakeRun([("sha256sum", cp(127)), ("md5sum", cp(0, md5 + " /d"))])
    )
    assert dp.check(args, "root@h") == 0


class FakeSock:
    def __init__(self, reply):
        self.reply, self.sent = reply, b""

    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False

    def settimeout(self, t):
        pass

    def recv(self, n):
        return b"Connected: UR Dashboard\n" if not self.sent else self.reply

    def sendall(self, b):
        self.sent += b


def test_deploy_refuses_when_playing(monkeypatch, src, capsys):
    s = FakeSock(b"PLAYING armctl.urp\n")
    monkeypatch.setattr(dp.socket, "create_connection", lambda *a, **k: s)
    f = FakeRun([])
    monkeypatch.setattr(subprocess, "run", f)
    assert dp.main(["h", "--src", str(src)]) == 1
    assert s.sent == b"programState\n" and f.calls == []
    assert "PLAYING" in capsys.readouterr().err


def test_deploy_command_sequence(monkeypatch, src):
    monkeypatch.setattr(dp.socket, "create_connection", lambda *a, **k: FakeSock(b"STOPPED x\n"))
    f = FakeRun([(".urp", cp(1)), ("sha256sum", cp(0, SHA + "  f"))])
    monkeypatch.setattr(subprocess, "run", f)
    assert dp.main(["h", "--src", str(src)]) == 0
    flat = [" ".join(c) for c in f.calls]
    scp = next(c for c in flat if c.startswith("scp"))
    assert scp.endswith("root@h:/programs/armctl_lib.script.new")
    mv = next(c for c in flat if " mv " in c)
    assert ".bak-" in mv and "/programs/armctl_lib.script.new /programs/armctl_lib.script" in mv
    assert flat.index(scp) < flat.index(mv)


def test_dry_run_runs_nothing(monkeypatch, src, capsys):
    def boom(*a, **k):
        raise AssertionError("executed")

    monkeypatch.setattr(subprocess, "run", boom)
    monkeypatch.setattr(dp.socket, "create_connection", boom)
    assert dp.main(["h", "--src", str(src), "--dry-run"]) == 0
    assert "scp" in capsys.readouterr().out


def test_deploy_refuses_urp_collision(monkeypatch, src, capsys):
    monkeypatch.setattr(dp.socket, "create_connection", lambda *a, **k: FakeSock(b"STOPPED x\n"))
    f = FakeRun([("test -e /programs/armctl.urp", cp(0))])
    monkeypatch.setattr(subprocess, "run", f)
    assert dp.main(["h", "--src", str(src), "--dest", "/programs/armctl.script"]) == 1
    assert not any(c[0] == "scp" for c in f.calls)
    assert "armctl.urp exists" in capsys.readouterr().err

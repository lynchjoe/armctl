"""Copy polyscope/armctl_lib.script to a UR controller (CB3, Polyscope 3.x) over ssh/scp.

One-time pendant setup (header of polyscope/armctl_lib.script): BeforeStart > Script (File)
/programs/armctl_lib.script, Robot Program > Script (Line) armctl_main(). After that,
updating the robot is replacing that file, then exiting and reloading the program on the
pendant (the Script (File) node is read at load; Play alone is untested). Polyscope exports <program>.script next to
<program>.urp on save, so deploy refuses a --dest whose .urp sibling exists (--force
overrides): the export would clobber the deployed source. Auth is ssh keys / agent / ~/.ssh/config;
ssh and scp prompt interactively if needed. No password is stored here.

Exit: 0 ok / identical, 1 differs or failure, 2 remote file missing (--check).
"""
from __future__ import annotations

import argparse
import hashlib
import shlex
import socket
import subprocess
import sys
import time
from pathlib import Path, PurePosixPath

TIMEOUT = 10
DASHBOARD_PORT = 29999


class DeployError(Exception):
    pass


def local_hash(path: Path, algo: str = "sha256") -> str:
    return hashlib.new(algo, path.read_bytes()).hexdigest()


def run(cmd: list[str], dry_run: bool = False) -> subprocess.CompletedProcess | None:
    print("+", " ".join(shlex.quote(c) for c in cmd))
    if dry_run:
        return None
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=TIMEOUT)
    except subprocess.TimeoutExpired as e:
        raise DeployError(f"timed out after {TIMEOUT}s: {cmd[0]} ...") from e
    except OSError as e:
        raise DeployError(f"cannot run {cmd[0]}: {e}") from e


def ssh_cmd(target: str, remote: str) -> list[str]:
    return ["ssh", "-o", f"ConnectTimeout={TIMEOUT}", target, remote]


def parse_hash_output(out: str) -> str:
    """First field of `sha256sum`/`md5sum` output."""
    parts = out.split()
    if not parts:
        raise DeployError(f"unparseable checksum output: {out!r}")
    return parts[0]


def remote_hash(target: str, path: str, dry_run: bool = False):
    """Return (algo, hexdigest), or None if the file is missing. Falls back to md5sum."""
    q = shlex.quote(path)
    r = run(ssh_cmd(target, f"test -e {q}"), dry_run)
    if r is None:
        run(ssh_cmd(target, f"sha256sum {q}"), True)
        return ("sha256", "<dry-run>")
    if r.returncode == 1:
        return None
    if r.returncode != 0:
        raise DeployError(f"ssh failed ({r.returncode}): {r.stderr.strip()}")
    for algo in ("sha256", "md5"):
        r = run(ssh_cmd(target, f"{algo}sum {q}"))
        if r.returncode == 0:
            return algo, parse_hash_output(r.stdout)
    raise DeployError(f"no sha256sum/md5sum on controller: {r.stderr.strip()}")


def parse_program_state(reply: str) -> str:
    """'PLAYING prog.urp' -> 'PLAYING'."""
    parts = reply.strip().split()
    if not parts or parts[0] not in ("PLAYING", "STOPPED", "PAUSED"):
        raise DeployError(f"unexpected dashboard reply: {reply!r}")
    return parts[0]


def dashboard_state(host: str) -> str:
    try:
        with socket.create_connection((host, DASHBOARD_PORT), timeout=TIMEOUT) as s:
            s.settimeout(TIMEOUT)
            s.recv(1024)  # banner "Connected: Universal Robots Dashboard Server"
            s.sendall(b"programState\n")
            return parse_program_state(s.recv(1024).decode(errors="replace"))
    except OSError as e:
        raise DeployError(f"dashboard {host}:{DASHBOARD_PORT} unreachable: {e}") from e


def check(args, target: str) -> int:
    src = Path(args.src)
    rem = remote_hash(target, args.dest, args.dry_run)
    if args.dry_run:
        return 0
    if rem is None:
        print(f"remote file missing: {args.dest}")
        return 2
    algo, rhash = rem
    lhash = local_hash(src, algo)
    print(f"local  {algo} {lhash}\nremote {algo} {rhash}")
    same = lhash == rhash
    print("identical" if same else "DIFFERENT")
    return 0 if same else 1


def deploy(args, target: str) -> int:
    src, dest = Path(args.src), args.dest
    new = dest + ".new"
    if not args.dry_run:
        if not src.is_file():
            raise DeployError(f"local file not found: {src}")
        if not args.force:
            state = dashboard_state(args.host)
            if state == "PLAYING":
                raise DeployError("pendant program is PLAYING; stop it first (or --force)")
            print(f"program state: {state}")
    else:
        print(f"(would check dashboard {args.host}:{DASHBOARD_PORT} programState)")

    clash = str(PurePosixPath(dest).with_suffix(".urp"))
    if dest.endswith(".script"):
        r = run(ssh_cmd(target, f"test -e {shlex.quote(clash)}"), args.dry_run)
        if r is not None and r.returncode == 0 and not args.force:
            raise DeployError(
                f"{clash} exists: Polyscope writes {dest} whenever that pendant program is "
                "saved, clobbering this file. Use a --dest name no pendant program has "
                "(e.g. armctl_lib.script), or --force."
            )

    old = remote_hash(target, dest, args.dry_run)
    r = run(["scp", "-o", f"ConnectTimeout={TIMEOUT}", str(src), f"{target}:{new}"], args.dry_run)
    if r is not None and r.returncode != 0:
        raise DeployError(f"scp failed: {r.stderr.strip()}")

    algo = old[0] if old else "sha256"
    q_new, q_dest = shlex.quote(new), shlex.quote(dest)
    r = run(ssh_cmd(target, f"{algo}sum {q_new}"), args.dry_run)
    if r is not None:
        if r.returncode != 0:
            raise DeployError(f"remote checksum failed: {r.stderr.strip()}")
        if parse_hash_output(r.stdout) != local_hash(src, algo):
            raise DeployError(f"checksum mismatch after copy; {new} left in place")

    steps = []
    if old:
        bak = f"{dest}.bak-{time.strftime('%Y%m%d-%H%M%S')}"
        steps.append(f"cp -p {q_dest} {shlex.quote(bak)}")
    steps.append(f"mv {q_new} {q_dest}")
    r = run(ssh_cmd(target, " && ".join(steps)), args.dry_run)
    if r is not None and r.returncode != 0:
        raise DeployError(f"remote backup/mv failed: {r.stderr.strip()}")

    if args.dry_run:
        return 0
    rc = check(args, target)
    if rc != 0:
        raise DeployError("post-deploy verification failed")
    print(
        "Deployed. On the pendant: stop the program, exit it and reload it (the Script (File) "
        "node is read at load; Play alone is untested). Save the program afterwards if you "
        "want the exported .urp/.script to match."
    )
    return 0


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("host")
    p.add_argument("--user", default="root")
    p.add_argument("--src", default="polyscope/armctl_lib.script")
    p.add_argument("--dest", default="/programs/armctl_lib.script")
    p.add_argument("--check", action="store_true", help="compare checksums only")
    p.add_argument("--dry-run", action="store_true", help="print commands, run nothing")
    p.add_argument("--force", action="store_true", help="skip the PLAYING and .urp-collision checks")
    args = p.parse_args(argv)
    target = f"{args.user}@{args.host}"
    try:
        if args.check:
            if not args.dry_run and not Path(args.src).is_file():
                raise DeployError(f"local file not found: {args.src}")
            return check(args, target)
        return deploy(args, target)
    except DeployError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())

"""Task runner. `pip install nox`, then `nox -s tests` / `nox -s lint`."""
import nox


@nox.session
def tests(session: nox.Session) -> None:
    session.install("-e", ".[dev]")
    session.run("pytest")


@nox.session
def lint(session: nox.Session) -> None:
    session.install("ruff", "mypy")
    session.run("ruff", "check", "src", "tests")
    session.run("mypy", "src")

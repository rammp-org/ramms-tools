# Developing ramms-tools

- [Running the tests](#running-the-tests): no Unreal needed.
- [Packaging rules a robot depends on](#packaging-rules-a-robot-depends-on).
- [Adding a tool or a call](#adding-a-tool-or-a-call).
- [Making a release](#making-a-release).
- [These docs](#these-docs).

## Running the tests

```bash
pip install -e '.[dev]'
pytest
```

The tests run without Unreal. `tests/fake_remote.py` is an offline stand-in for
Remote Control: `FakeRemote` replaces only `UnrealRemote`'s HTTP transport, so
everything above it runs as it does against the engine, answering from recorded
responses.
- **RAMMP Gen1** is built from live captures of the public curb pawn
  (`tests/fixtures/gen1`).
- **RAMMP Gen2** (the lift-drive) is built from captures of the same shape with
  neutral names and made-up geometry (`tests/fixtures/gen2`), because the real
  robot is private.

Bags for `ramms-bag` are built in the tests with `ramms_tools.rosbag`'s
encoder (`tests/rosbag_fixtures.py`), so no recording is needed either.

## Packaging rules a robot depends on

[rammp-UI-bridge](https://github.com/rammp-org/rammp-UI-bridge) pip-installs
this package into the system Python of a ROS 2 Humble robot, so two version
constraints decide whether that install quietly breaks the host.
`tests/test_packaging.py` checks both:

- **Keep the NumPy floor at 1.21.** Raising it makes pip upgrade the system
  NumPy, and Ubuntu 22.04's `python3-scipy` 1.8.0 is built against NumPy < 1.25,
  so every ROS node that imports SciPy then fails.
- **Keep setuptools capped (`<80`).** Dropping the cap breaks the colcon build
  on the robot.

Both look harmless in a diff and only show up on the robot. New dependencies go
in an extra, not in `dependencies`, unless every tool needs them.

## Adding a tool or a call

- **A command:** add it to `[project.scripts]` in `pyproject.toml`, with its
  module in `src/ramms_tools/scripts/`. Give it `--host`, `--port` and
  `--verbose` like the others, and a module docstring with examples (its
  `--help` shows it).
- **A new Unreal function:** UE 5.6 and later refuse a remote call that isn't
  allow-listed. Add the function, not its whole class, to the project's
  `Config/DefaultRemoteControl.ini` (RAMMS, and RammpUI if it applies), and to
  the table in [The allow-list](remote-control.md#the-allow-list).
- **A test** against `FakeRemote`, with a recorded response for the new call.
- **The docs:** the guide the tool belongs to, the [CLI reference](cli.md), and
  `docs/_meta.js` for a new page.

## Making a release

The version is single-sourced from `ramms_tools.__version__`
(`src/ramms_tools/__init__.py`), so a tag, the installed metadata and the module
can't disagree.

1. Bump `__version__` on `main`.
2. Tag the merge, for example `git tag v0.6.0 && git push origin v0.6.0`.
3. Publish a GitHub release for the tag that says what changed:
   `gh release create v0.6.0 --notes-file notes.md`.

Consumers pin a tag: rammp-UI-bridge's `setup.py`, Dockerfile and README name
the one they install. A release that changes something they use is followed by
a bump there.

## These docs

This folder is published on the RAMMP docs site at `/ramms-tools/`
(rammp-org/rammp-org.github.io composes it from `main`, every six hours).
- `docs/_meta.js` sets the sidebar's order and titles, so add a new page there.
- Link pages with relative `.md` links. A link that leaves `docs/` (the README,
  an example) becomes a GitHub link on the site.
- Never link the site by its absolute URL from `docs/`, and never leave a
  relative link that resolves to nothing. The site's link check fails on either,
  and that stops the whole site from deploying.

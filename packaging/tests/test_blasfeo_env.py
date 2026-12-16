"""The `blasfeo` pixi env: the libblasfeo the native stack builds PIQP against.

The env's prefix becomes an include directory of PIQP's consumers, so it holds libblasfeo and
its dependencies and nothing else. On x86-64 it holds the X64_INTEL_CORE build: conda-forge
numbers it 100+n with `_x86_64-microarch-level >=1`; the 300+n builds are X64_INTEL_HASWELL
(`>=3`) and would not run on every x86-64 machine a wheel installs on.
"""

import tomllib
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
ENV = "blasfeo"
PACKAGE = "libblasfeo"
VERSION = "0.1.4.3"
# The build of each platform's lock: the X64_INTEL_CORE builds on x86-64, the only build of the
# others (ARMV8A_APPLE_M1 on osx-arm64, ARMV8A_ARM_CORTEX_A76 on linux-aarch64).
BUILDS = {
    "linux-64": "h5477f3f_102",
    "win-64": "hb6b5667_102",
    "osx-arm64": "hadf3516_102",
    "linux-aarch64": "h39cb2c2_102",
}
X86_64 = ("linux-64", "win-64")
CORE_MICROARCH = "_x86_64-microarch-level >=1"


def lock() -> dict:
    return yaml.safe_load((ROOT / "pixi.lock").read_text())


def records() -> dict[str, dict]:
    """Every package record of the lock, by URL."""
    return {record["conda"]: record for record in lock()["packages"] if "conda" in record}


def name_version_build(url: str) -> tuple[str, str, str]:
    stem = url.rsplit("/", 1)[1].removesuffix(".conda").removesuffix(".tar.bz2")
    name, version, build = stem.rsplit("-", 2)
    return name, version, build


def env_urls(platform: str) -> list[str]:
    packages = lock()["environments"][ENV]["packages"][platform]
    return [entry["conda"] for entry in packages]


def test_env_exists_for_every_platform():
    platforms = tomllib.loads((ROOT / "pyproject.toml").read_text())["tool"]["pixi"]["workspace"][
        "platforms"
    ]
    assert sorted(lock()["environments"][ENV]["packages"]) == sorted(platforms)
    assert sorted(platforms) == sorted(BUILDS)


@pytest.mark.parametrize("platform", sorted(BUILDS))
def test_env_holds_the_pinned_build(platform):
    found = [name_version_build(url) for url in env_urls(platform)]
    assert [(v, b) for n, v, b in found if n == PACKAGE] == [(VERSION, BUILDS[platform])]


@pytest.mark.parametrize("platform", X86_64)
def test_x86_64_build_is_x64_intel_core(platform):
    (url,) = [url for url in env_urls(platform) if name_version_build(url)[0] == PACKAGE]
    assert CORE_MICROARCH in records()[url]["depends"]


@pytest.mark.parametrize("platform", sorted(BUILDS))
def test_env_holds_only_libblasfeo_and_its_dependencies(platform):
    urls = env_urls(platform)
    by_name = {name_version_build(url)[0]: url for url in urls}
    reached: set[str] = set()
    queue = [PACKAGE]
    while queue:
        name = queue.pop()
        if name in reached or name.startswith("__"):
            continue
        reached.add(name)
        queue += [spec.split()[0] for spec in records()[by_name[name]].get("depends", [])]
    assert set(by_name) == reached


def test_env_moves_no_other_env():
    environment = tomllib.loads((ROOT / "pyproject.toml").read_text())["tool"]["pixi"][
        "environments"
    ][ENV]
    assert environment["features"] == [ENV]
    assert environment["no-default-feature"] is True
    assert environment.get("solve-group") in (None, ENV)


def native_stack_invocations(tasks: dict) -> list[str]:
    """Each `scripts/native_stack.py` call of the native-build and install tasks."""
    calls = []
    for task in ("native-build", "install"):
        command = tasks[task]["cmd"]
        calls += [part for part in command.split("&&") if "native_stack.py" in part]
    return calls


@pytest.mark.parametrize("target", [None, "osx-arm64"])
def test_tasks_pass_the_blasfeo_prefix(target):
    pixi = tomllib.loads((ROOT / "pyproject.toml").read_text())["tool"]["pixi"]
    tasks = pixi["tasks"] if target is None else pixi["target"][target]["tasks"]
    calls = native_stack_invocations(tasks)
    assert calls
    for call in calls:
        assert "--blasfeo-prefix" in call, call
        assert f"-e {ENV}" in call, call

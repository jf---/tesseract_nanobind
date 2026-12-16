"""A native install built against one libblasfeo is never served to a build against another.

trajopt compiles PIQP against BLASFEO's headers, which fix the kernel target (blasfeo_target.h:
X64_INTEL_CORE or X64_INTEL_HASWELL) and its block sizes. So the conda record of the libblasfeo in
`$BLASFEO_PREFIX`, the locked pixi env every leg resolves before the native cache, is part of the
native artifact's key, as macOS's libomp record is.
"""

import importlib.util
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
# The cache imports scripts/gh_cli.py, as it does run as a script.
sys.path.insert(0, str(ROOT / "scripts"))

CORE = ("libblasfeo", "0.1.4.3", "h5477f3f_102")
HASWELL = ("libblasfeo", "0.1.4.3", "h867a947_302")


def load_cache_module():
    spec = importlib.util.spec_from_file_location("wheel_cache", ROOT / "scripts/wheel_cache.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def blasfeo_env(prefix: Path, record: tuple[str, str, str]) -> Path:
    """A conda prefix whose conda-meta holds one libblasfeo record."""
    name, version, build = record
    meta = prefix / "conda-meta"
    meta.mkdir(parents=True)
    (meta / f"{name}-{version}-{build}.json").write_text(
        json.dumps({"name": name, "version": version, "build": build})
    )
    return prefix


@pytest.fixture
def hosted_linux(monkeypatch):
    cache = load_cache_module()
    monkeypatch.setenv("ImageVersion", "20261214.1")
    monkeypatch.setattr(cache.sys, "platform", "linux")
    monkeypatch.setattr(cache, "command", lambda *args, **kwargs: "c++ (GCC) 13.3.0")
    return cache


def test_the_blasfeo_build_keys_the_native_artifact(tmp_path, hosted_linux, monkeypatch):
    cache = hosted_linux
    names = []
    for record in (CORE, HASWELL):
        monkeypatch.setenv("BLASFEO_PREFIX", str(blasfeo_env(tmp_path / record[2], record)))
        environment = cache.build_environment("linux-x64", tmp_path)
        assert environment["blasfeo"] == " ".join(record)
        names.append(cache.native_artifact_name(environment))
    assert names[0] != names[1]


def test_no_blasfeo_prefix_is_an_error(tmp_path, hosted_linux, monkeypatch):
    monkeypatch.delenv("BLASFEO_PREFIX", raising=False)
    with pytest.raises(hosted_linux.MissingBuildEnvironmentError, match="BLASFEO_PREFIX"):
        hosted_linux.build_environment("linux-x64", tmp_path)


def test_a_prefix_without_one_libblasfeo_record_is_an_error(tmp_path, hosted_linux, monkeypatch):
    (tmp_path / "empty" / "conda-meta").mkdir(parents=True)
    monkeypatch.setenv("BLASFEO_PREFIX", str(tmp_path / "empty"))
    with pytest.raises(hosted_linux.CondaRecordError, match="libblasfeo"):
        hosted_linux.build_environment("linux-x64", tmp_path)


def test_the_linux_action_is_a_native_input():
    assert load_cache_module().native_inputs_changed([".github/actions/native-linux/action.yml"])

"""The native stack builds trajopt's PIQP against a BLASFEO prefix, or not at all.

PIQP's `sparse_multistage` KKT solvers exist only in a PIQP built with BLASFEO. The stack takes
libblasfeo from the locked `blasfeo` pixi env (`--blasfeo-prefix`) and hands it to trajopt by
path; it refuses to build, or to build the bindings, without one.
"""

import importlib.util
import shlex
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location("native_stack", ROOT / "scripts/native_stack.py")
assert _spec is not None and _spec.loader is not None
native_stack = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(native_stack)

LINUX = "x64-linux-dynamic-release"
OSX = "arm64-osx-dynamic-release"
WINDOWS = "x64-windows-release"
TRIPLETS = (LINUX, OSX, WINDOWS)
# The conda package's layout per OS: (root under the prefix, link library, runtime directory).
LAYOUT = {
    LINUX: ("", "lib/libblasfeo.so", "lib"),
    OSX: ("", "lib/libblasfeo.dylib", "lib"),
    WINDOWS: ("Library", "lib/blasfeo.lib", "bin"),
}


def fake_blasfeo_prefix(prefix: Path, triplet: str, target: str = "X64_INTEL_CORE") -> Path:
    """A conda prefix holding libblasfeo as conda-forge lays it out; returns the BLASFEO root."""
    below, library, _ = LAYOUT[triplet]
    root = prefix / below if below else prefix
    (root / "include").mkdir(parents=True)
    (root / "include" / "blasfeo_target.h").write_text(f"#define TARGET_{target}\n")
    (root / library).parent.mkdir(parents=True, exist_ok=True)
    (root / library).write_bytes(b"library")
    if triplet == WINDOWS:
        (root / "bin").mkdir()
        (root / "bin" / "blasfeo.dll").write_bytes(b"dll")
    config = root / "share" / "cmake" / "blasfeo"
    config.mkdir(parents=True)
    (config / "blasfeoConfig.cmake").write_text("# blasfeo\n")
    return root


def fake_libomp_prefix(prefix: Path) -> Path:
    (prefix / "include").mkdir(parents=True)
    (prefix / "include" / "omp.h").touch()
    (prefix / "lib").mkdir()
    (prefix / "lib" / "libomp.dylib").touch()
    return prefix


def make_stack(tmp_path: Path, triplet: str, blasfeo_prefix: Path | None):
    root = tmp_path / "native"
    return native_stack.Stack(
        triplet=triplet,
        root=root,
        binary_cache=root / "vcpkg_cache",
        libomp_prefix=fake_libomp_prefix(tmp_path / "libomp") if triplet == OSX else None,
        blasfeo_prefix=blasfeo_prefix,
    )


@pytest.fixture(autouse=True)
def no_tools(monkeypatch):
    """colcon, cmake, ninja and the compiler need not be installed to build the commands."""
    monkeypatch.setattr(native_stack, "require_tool", lambda name: name)
    monkeypatch.setattr(native_stack, "tool_version", lambda *args: f"{args[0]} 1.0")


@pytest.mark.parametrize("triplet", TRIPLETS)
def test_colcon_refuses_without_blasfeo_prefix(tmp_path, triplet):
    stack = make_stack(tmp_path, triplet, None)
    with pytest.raises(native_stack.MissingBlasfeoPrefixError):
        native_stack.colcon_command(stack)


@pytest.mark.parametrize("triplet", TRIPLETS)
def test_binding_env_refuses_without_blasfeo_prefix(tmp_path, triplet):
    stack = make_stack(tmp_path, triplet, None)
    with pytest.raises(native_stack.MissingBlasfeoPrefixError):
        native_stack.colcon_identity(stack)
    with pytest.raises(native_stack.MissingBlasfeoPrefixError):
        stack.binding_env()


@pytest.mark.parametrize("command", ["all", "colcon", "exec"])
def test_command_line_refuses_before_any_stage(tmp_path, monkeypatch, command):
    def never(*args, **kwargs):
        raise AssertionError("ran a stage or a command without a BLASFEO prefix")

    monkeypatch.setattr(native_stack, "stage", never)
    monkeypatch.setattr(native_stack, "run", never)
    argv = [command, "--triplet", LINUX, "--root", str(tmp_path / "native")]
    with pytest.raises(native_stack.MissingBlasfeoPrefixError):
        native_stack.main([*argv, "--", "true"] if command == "exec" else argv)


@pytest.mark.parametrize("command", ["all", "exec"])
def test_command_line_refuses_an_empty_prefix(tmp_path, monkeypatch, command):
    """A task's `$(...)` that printed nothing must not stand for the working directory."""
    monkeypatch.setattr(native_stack, "stage", lambda *args: None)
    monkeypatch.setattr(native_stack, "run", lambda *args, **kwargs: None)
    argv = [command, "--triplet", LINUX, "--root", str(tmp_path / "native"), "--blasfeo-prefix="]
    with pytest.raises(native_stack.MissingBlasfeoPrefixError):
        native_stack.main([*argv, "--", "true"] if command == "exec" else argv)


@pytest.mark.parametrize("missing", ["include/blasfeo_target.h", "library", "config"])
@pytest.mark.parametrize("triplet", TRIPLETS)
def test_a_prefix_without_blasfeo_is_refused(tmp_path, triplet, missing):
    prefix = tmp_path / "env"
    root = fake_blasfeo_prefix(prefix, triplet)
    _, library, _ = LAYOUT[triplet]
    relative = {
        "include/blasfeo_target.h": "include/blasfeo_target.h",
        "library": library,
        "config": "share/cmake/blasfeo/blasfeoConfig.cmake",
    }[missing]
    (root / relative).unlink()
    stack = make_stack(tmp_path, triplet, prefix)
    with pytest.raises(native_stack.InvalidBlasfeoPrefixError):
        native_stack.colcon_command(stack)


@pytest.mark.parametrize("triplet", TRIPLETS)
def test_colcon_hands_blasfeo_to_trajopt_by_path(tmp_path, triplet):
    prefix = tmp_path / "env"
    root = fake_blasfeo_prefix(prefix, triplet)
    stack = make_stack(tmp_path, triplet, prefix)
    args, env = native_stack.colcon_command(stack)
    cmake_args = args[args.index("--cmake-args") + 1 :]
    assert f"-DTRAJOPT_PIQP_BLASFEO_ROOT={root.as_posix()}" in cmake_args
    assert f"-Dblasfeo_DIR={(root / 'share/cmake/blasfeo').as_posix()}" in cmake_args
    assert str(prefix) not in env["CMAKE_PREFIX_PATH"]
    assert prefix.as_posix() not in env["CMAKE_PREFIX_PATH"]


def test_windows_root_is_the_library_directory(tmp_path):
    prefix = tmp_path / "env"
    fake_blasfeo_prefix(prefix, WINDOWS)
    stack = make_stack(tmp_path, WINDOWS, prefix)
    assert stack.blasfeo_root() == prefix / "Library"


@pytest.mark.parametrize("triplet", TRIPLETS)
def test_binding_env_finds_blasfeo_config_and_library(tmp_path, triplet):
    prefix = tmp_path / "env"
    root = fake_blasfeo_prefix(prefix, triplet)
    stack = make_stack(tmp_path, triplet, prefix)
    env = stack.binding_env()
    # scikit-build-core splits CMAKE_ARGS with shlex, POSIX rules on every OS.
    cmake_args = shlex.split(env["CMAKE_ARGS"])
    assert f"-Dblasfeo_DIR={(root / 'share/cmake/blasfeo').as_posix()}" in cmake_args
    assert str(prefix) not in env["CMAKE_PREFIX_PATH"]
    variable = {LINUX: "LD_LIBRARY_PATH", OSX: "DYLD_LIBRARY_PATH", WINDOWS: "PATH"}[triplet]
    runtime = stack.blasfeo_runtime_dir()
    assert str(runtime) in env[variable].split(native_stack.os.pathsep)
    if triplet != LINUX:
        assert runtime == root / LAYOUT[triplet][2]


def test_macos_binding_env_keeps_its_deployment_target_and_openmp(tmp_path):
    prefix = tmp_path / "env"
    fake_blasfeo_prefix(prefix, OSX)
    cmake_args = shlex.split(make_stack(tmp_path, OSX, prefix).binding_env()["CMAKE_ARGS"])
    assert f"-DCMAKE_OSX_DEPLOYMENT_TARGET={native_stack.OSX_DEPLOYMENT_TARGET}" in cmake_args
    assert "-DOpenMP_CXX_FLAGS=-Xpreprocessor -fopenmp" in cmake_args


def test_a_different_blasfeo_is_not_up_to_date(tmp_path):
    """Content-addressed: another BLASFEO build (target, library) rebuilds the colcon stage."""
    prefix = tmp_path / "env"
    root = fake_blasfeo_prefix(prefix, LINUX, target="X64_INTEL_CORE")
    stack = make_stack(tmp_path, LINUX, prefix)
    identities = [native_stack.colcon_identity(stack)]
    (root / "include" / "blasfeo_target.h").write_text("#define TARGET_X64_INTEL_HASWELL\n")
    identities.append(native_stack.colcon_identity(stack))
    (root / "lib" / "libblasfeo.so").write_bytes(b"another library")
    identities.append(native_stack.colcon_identity(stack))
    assert len({identity["blasfeo"] for identity in identities}) == 3
    rest = [{k: v for k, v in identity.items() if k != "blasfeo"} for identity in identities]
    assert rest[0] == rest[1] == rest[2]


@pytest.mark.parametrize("recorded", [None, "another BLASFEO"])
def test_a_colcon_stage_built_against_another_blasfeo_starts_clean(tmp_path, monkeypatch, recorded):
    """The PIQP of the earlier build sits in ws/install; trajopt would find it and not rebuild.

    `recorded` None: the install predates BLASFEO (no "blasfeo" in its identity).
    """
    prefix = tmp_path / "env"
    fake_blasfeo_prefix(prefix, LINUX)
    stack = make_stack(tmp_path, LINUX, prefix)
    stale = {"build": stack.root / "ws" / "build", "install": stack.install}
    for directory in stale.values():
        (directory / "lib" / "cmake" / "piqp").mkdir(parents=True)
    identity = {k: v for k, v in native_stack.colcon_identity(stack).items() if k != "blasfeo"}
    if recorded is not None:
        identity["blasfeo"] = recorded
    identity["rosinstall"] = "an earlier rosinstall"
    native_stack.write_identity(stack.install, identity)
    seen = {}

    def build_colcon(s):
        seen.update({name: d.exists() for name, d in stale.items()})
        s.install.mkdir(parents=True)  # as colcon does

    monkeypatch.setattr(native_stack, "build_colcon", build_colcon)

    native_stack.stage("colcon", stack)

    assert seen == {"build": False, "install": False}


def test_a_colcon_stage_with_the_same_blasfeo_builds_over_its_install(tmp_path, monkeypatch):
    """Any other input change keeps the incremental build (ccache, colcon's own skipping)."""
    prefix = tmp_path / "env"
    fake_blasfeo_prefix(prefix, LINUX)
    stack = make_stack(tmp_path, LINUX, prefix)
    (stack.install / "lib").mkdir(parents=True)
    identity = native_stack.colcon_identity(stack)
    identity["rosinstall"] = "an earlier rosinstall"
    native_stack.write_identity(stack.install, identity)
    seen = {}
    monkeypatch.setattr(
        native_stack, "build_colcon", lambda s: seen.update(kept=(s.install / "lib").is_dir())
    )

    native_stack.stage("colcon", stack)

    assert seen == {"kept": True}


def test_vcpkg_identity_does_not_depend_on_blasfeo(tmp_path):
    """vcpkg builds nothing against BLASFEO: a new libblasfeo must not rebuild it."""
    fake_blasfeo_prefix(tmp_path / "env", LINUX)
    with_prefix = native_stack.vcpkg_identity(make_stack(tmp_path, LINUX, tmp_path / "env"))
    without = native_stack.vcpkg_identity(make_stack(tmp_path, LINUX, None))
    assert with_prefix == without


def test_linux_loader_path_offers_libblasfeo_alone(tmp_path):
    """conda's lib/ beside libblasfeo also holds libgomp and libgcc_s; none may shadow the system's."""
    prefix = tmp_path / "env"
    root = fake_blasfeo_prefix(prefix, LINUX)
    (root / "lib" / "libblasfeo.so.0").write_bytes(b"library")
    (root / "lib" / "libgomp.so.1").write_bytes(b"conda's libgomp")
    stack = make_stack(tmp_path, LINUX, prefix)

    entries = stack.runtime_library_env()["LD_LIBRARY_PATH"].split(native_stack.os.pathsep)

    assert str(root / "lib") not in entries
    offered = [p.name for entry in entries if Path(entry).is_dir() for p in Path(entry).iterdir()]
    assert "libblasfeo.so.0" in offered
    assert "libgomp.so.1" not in offered

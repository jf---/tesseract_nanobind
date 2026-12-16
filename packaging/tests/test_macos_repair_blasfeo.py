"""The macOS repair bundles conda's libblasfeo from the `--lib-dir` of the blasfeo env.

libpiqp loads `@rpath/libblasfeo.0.dylib`; in the blasfeo env that name is a symlink to
`libblasfeo.0.1.4.3.dylib`, built for macOS 11.0, below the wheel's deployment target.
"""

import importlib.util
import sys
from pathlib import Path

import pytest

_SCRIPT = Path(__file__).resolve().parents[2] / "scripts" / "repair_macos_wheel.py"
# The repair reads the deployment target from scripts/native_stack.py, as it does run as a script.
sys.path.insert(0, str(_SCRIPT.parent))
_spec = importlib.util.spec_from_file_location("blasfeo_repair", _SCRIPT)
assert _spec is not None and _spec.loader is not None
repair = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = repair
_spec.loader.exec_module(repair)

SONAME = "libblasfeo.0.dylib"
REAL = "libblasfeo.0.1.4.3.dylib"
# LC_BUILD_VERSION minos of conda-forge's libblasfeo 0.1.4.3 hadf3516_102.
CONDA_MINOS = (11, 0, 0)


def test_libblasfeo_is_bundled_from_the_blasfeo_lib_dir(tmp_path, monkeypatch):
    tmp_path = tmp_path.resolve()
    root = tmp_path / "wheel"
    extension = root / repair.PACKAGE / "_trajopt_sqp.so"
    extension.parent.mkdir(parents=True)
    extension.touch()
    native = tmp_path / "install" / "lib"
    native.mkdir(parents=True)
    (native / "libpiqp.dylib").write_bytes(b"piqp")
    blasfeo = tmp_path / "blasfeo" / "lib"
    blasfeo.mkdir(parents=True)
    (blasfeo / REAL).write_bytes(b"blasfeo")
    (blasfeo / SONAME).symlink_to(REAL)
    (blasfeo / "libblasfeo.dylib").symlink_to(REAL)

    commands = {
        "_trajopt_sqp.so": repair.MachO(None, ("@rpath/libpiqp.dylib",), (str(native),)),
        "libpiqp.dylib": repair.MachO(
            "@rpath/libpiqp.dylib", (f"@rpath/{SONAME}", "/usr/lib/libSystem.B.dylib"), ()
        ),
        REAL: repair.MachO(
            f"@rpath/{SONAME}", ("/usr/lib/libSystem.B.dylib",), ("@loader_path/",), CONDA_MINOS
        ),
    }
    edits: dict[str, list[str]] = {}

    def install_name_tool(args, **kwargs):
        if args[0] == "install_name_tool":
            edits[Path(args[-1]).name] = args[1:-1]

    monkeypatch.setattr(repair, "read_macho", lambda image: commands[image.name])
    monkeypatch.setattr(repair.subprocess, "run", install_name_tool)

    minimum_os = repair.bundle_anchored_closure(root, (native, blasfeo))

    bundled = root / repair.BUNDLE / REAL
    assert bundled.read_bytes() == b"blasfeo"
    assert not (root / repair.BUNDLE / SONAME).exists()
    assert edits["libpiqp.dylib"][:3] == ["-change", f"@rpath/{SONAME}", f"@loader_path/{REAL}"]
    assert edits[REAL] == ["-delete_rpath", "@loader_path/", "-id", f"@loader_path/{REAL}"]
    assert minimum_os[f"{repair.BUNDLE}/{REAL}"] == CONDA_MINOS
    repair.check_deployment_target(minimum_os, repair.DEPLOYMENT_TARGET)


def test_libblasfeo_outside_the_given_lib_dirs_is_missing(tmp_path, monkeypatch):
    """Without the blasfeo env's --lib-dir the repair fails; it never looks elsewhere."""
    tmp_path = tmp_path.resolve()
    root = tmp_path / "wheel"
    extension = root / repair.PACKAGE / "_trajopt_sqp.so"
    extension.parent.mkdir(parents=True)
    extension.touch()
    native = tmp_path / "install" / "lib"
    native.mkdir(parents=True)
    (native / "libpiqp.dylib").write_bytes(b"piqp")
    commands = {
        "_trajopt_sqp.so": repair.MachO(None, ("@rpath/libpiqp.dylib",), ()),
        "libpiqp.dylib": repair.MachO("@rpath/libpiqp.dylib", (f"@rpath/{SONAME}",), ()),
    }
    monkeypatch.setattr(repair, "read_macho", lambda image: commands[image.name])
    monkeypatch.setattr(repair.subprocess, "run", lambda *args, **kwargs: None)
    with pytest.raises(repair.MissingDylibError, match=SONAME):
        repair.bundle_anchored_closure(root, (native,))

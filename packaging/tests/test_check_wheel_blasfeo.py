"""Contracts of the wheel check that the bundled BLASFEO is the X64_INTEL_CORE build on x86-64."""

import importlib.util
import sys
import zipfile
from pathlib import Path

import pytest

_SCRIPT = Path(__file__).resolve().parents[2] / "scripts" / "check_wheel_blasfeo.py"
_spec = importlib.util.spec_from_file_location("check_wheel_blasfeo", _SCRIPT)
assert _spec is not None and _spec.loader is not None
check = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = check
_spec.loader.exec_module(check)

# What blasfeo_processor_library_features stores, read from the disassembly of conda-forge's
# libblasfeo 0.1.4.3: linux-64 and win-64 build 102 (X64_INTEL_CORE) 0x8, linux-64 build 302
# (X64_INTEL_HASWELL) 0x6, osx-arm64 build 102 (ARMV8A_APPLE_M1) 0x0.
CORE = 0x8
HASWELL = 0x6
APPLE_M1 = 0x0
SANDY_BRIDGE = check.FEATURE_AVX | check.FEATURE_SSE3
ARMV8A = check.FEATURE_ARM


@pytest.mark.parametrize("machine", ["x86_64", "AMD64", "amd64"])
def test_x86_64_machine_names_normalise(machine):
    assert check.normalize_arch(machine) == "x86_64"


@pytest.mark.parametrize("machine", ["arm64", "aarch64", "ARM64"])
def test_arm64_machine_names_normalise(machine):
    assert check.normalize_arch(machine) == "arm64"


def test_unknown_machine_is_refused():
    with pytest.raises(check.UnsupportedArchitectureError):
        check.normalize_arch("ppc64le")


def test_x86_64_accepts_the_core_build():
    assert "X64_INTEL_CORE" in check.judge("x86_64", CORE)


@pytest.mark.parametrize(
    "features",
    [HASWELL, SANDY_BRIDGE, check.FEATURE_FMA | CORE, check.FEATURE_AVX2 | CORE],
    ids=["haswell", "sandy-bridge", "fma", "avx2"],
)
def test_x86_64_refuses_avx_avx2_or_fma(features):
    with pytest.raises(check.WrongMicroarchitectureError, match="AVX|FMA"):
        check.judge("x86_64", features)


@pytest.mark.parametrize("features", [0, ARMV8A], ids=["generic", "arm"])
def test_x86_64_refuses_anything_but_exactly_sse3(features):
    with pytest.raises(check.WrongMicroarchitectureError):
        check.judge("x86_64", features)


@pytest.mark.parametrize("features", [APPLE_M1, ARMV8A])
def test_arm64_reports_without_judging(features):
    assert "arm64" in check.judge("arm64", features)


def test_feature_names_follow_the_header_flags():
    assert check.feature_names(HASWELL) == "AVX2 FMA"
    assert check.feature_names(0xF) == "AVX AVX2 FMA SSE3"
    assert check.feature_names(ARMV8A) == "NEON"
    assert check.feature_names(0) == "none"


@pytest.mark.parametrize(
    "member",
    [
        "tesseract_robotics_nanobind.libs/libblasfeo-1a2b3c4d.so.0",  # auditwheel
        "tesseract_robotics_nanobind.libs/blasfeo-0f9e8d7c6b5a49382716051423324150.dll",  # delvewheel
        "tesseract_robotics/.dylibs/libblasfeo.0.dylib",  # repair_macos_wheel.py
    ],
)
def test_the_one_bundled_blasfeo_is_found_among_the_wheel_members(member):
    others = [
        "tesseract_robotics/__init__.py",
        "tesseract_robotics_nanobind.libs/libtrajopt_sqp-0a1b2c3d.so",
        "tesseract_robotics_nanobind.libs/libblasfeo_ref-0a1b2c3d.so.0",
        "tesseract_robotics/include/blasfeo.h",
    ]
    assert check.select_bundled([*others, member]) == member


def test_no_bundled_blasfeo_is_refused():
    with pytest.raises(check.NoBundledBlasfeoError):
        check.select_bundled(["tesseract_robotics/__init__.py"])


def test_two_bundled_blasfeo_copies_are_refused():
    with pytest.raises(check.MultipleBundledBlasfeoError):
        check.select_bundled(["a.libs/libblasfeo-1a2b3c4d.so.0", "b.libs/libblasfeo-5e6f7a8b.so.0"])


def _fake_wheel(path: Path, members: dict[str, bytes]) -> Path:
    with zipfile.ZipFile(path, "w") as wheel:
        for name, data in members.items():
            wheel.writestr(name, data)
    return path


def test_the_bundled_library_is_extracted_from_a_wheel(tmp_path):
    member = "tesseract_robotics_nanobind.libs/libblasfeo-1a2b3c4d.so.0"
    wheel = _fake_wheel(
        tmp_path / "tesseract_robotics_nanobind-0.0.0-cp312-abi3-manylinux_2_39_x86_64.whl",
        {"tesseract_robotics/__init__.py": b"", member: b"ELF"},
    )
    work = tmp_path / "work"
    work.mkdir()
    library = check.bundled_library(wheel, work)
    assert library.name == "libblasfeo-1a2b3c4d.so.0"
    assert library.read_bytes() == b"ELF"
    assert library.is_relative_to(work)


def test_the_renamed_runtime_dlls_next_to_the_library_are_extracted_with_it(tmp_path):
    libs = "tesseract_robotics_nanobind.libs"
    wheel = _fake_wheel(
        tmp_path / "tesseract_robotics_nanobind-0.0.0-cp312-abi3-win_amd64.whl",
        {
            "tesseract_robotics/__init__.py": b"",
            f"{libs}/blasfeo-0f9e8d7c.dll": b"MZ",
            f"{libs}/vcruntime140-1a2b3c4d.dll": b"MZ",
        },
    )
    work = tmp_path / "work"
    check.bundled_library(wheel, work)
    assert (work / libs / "vcruntime140-1a2b3c4d.dll").is_file()
    assert not (work / "tesseract_robotics").exists()


def test_a_wheel_without_blasfeo_is_refused(tmp_path):
    wheel = _fake_wheel(tmp_path / "x-0-py3-none-any.whl", {"tesseract_robotics/__init__.py": b""})
    with pytest.raises(check.NoBundledBlasfeoError):
        check.bundled_library(wheel, tmp_path)


def test_the_bundled_library_is_found_in_an_installed_package_dir(tmp_path):
    bundle = tmp_path / "tesseract_robotics" / ".dylibs"
    bundle.mkdir(parents=True)
    library = bundle / "libblasfeo.0.1.4.3.dylib"
    library.write_bytes(b"MachO")
    # Symlinked aliases of the one copy are not further copies.
    (bundle / "libblasfeo.0.dylib").symlink_to(library.name)
    assert check.bundled_library(tmp_path, tmp_path / "unused") == library


def test_an_input_that_is_neither_a_wheel_nor_a_directory_is_refused(tmp_path):
    with pytest.raises(check.UnsupportedInputError):
        check.bundled_library(tmp_path / "missing.whl", tmp_path)
    archive = tmp_path / "x.tar"
    archive.write_bytes(b"")
    with pytest.raises(check.UnsupportedInputError):
        check.bundled_library(archive, tmp_path)

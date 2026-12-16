"""Assert a repaired wheel bundles the BLASFEO build for its micro-architecture.

The x86-64 wheels bundle conda-forge's libblasfeo built for TARGET=X64_INTEL_CORE (SSE3 kernels,
any x86-64 CPU), never X64_INTEL_SANDY_BRIDGE or X64_INTEL_HASWELL (AVX, AVX2, FMA): a wheel runs
on whatever CPU pip installs it on, and those kernels end in SIGILL without the instructions. The
bundled library reports the instruction sets it was compiled for through
`blasfeo_processor_library_features` (include/blasfeo_processor_features.h); this loads the
bundled copy itself, not the one in the build env. On arm64 the features are reported, not judged.

Example:
    ```bash
    python scripts/check_wheel_blasfeo.py wheelhouse/*.whl --work-dir "$RUNNER_TEMP/blasfeo-check"
    python scripts/check_wheel_blasfeo.py .venv/lib/python3.12/site-packages --work-dir unused
    ```
"""

import argparse
import ctypes
import platform
import re
import sys
import zipfile
from collections.abc import Iterable
from pathlib import Path, PurePosixPath
from typing import Literal

Arch = Literal["x86_64", "arm64"]

# BLASFEO_PROCESSOR_FEATURES flags of include/blasfeo_processor_features.h (libblasfeo 0.1.4.3).
FEATURE_AVX = 0x0001
FEATURE_AVX2 = 0x0002
FEATURE_FMA = 0x0004
FEATURE_SSE3 = 0x0008
# The header gives VFPv3, NEON, VFPv4 and NEONv2 one value; the library cannot tell them apart.
FEATURE_ARM = 0x0100
FEATURE_NAMES = (
    (FEATURE_AVX, "AVX"),
    (FEATURE_AVX2, "AVX2"),
    (FEATURE_FMA, "FMA"),
    (FEATURE_SSE3, "SSE3"),
    (FEATURE_ARM, "NEON"),
)
# blasfeo_processor_library_features of a TARGET=X64_INTEL_CORE build: SSE3 alone (0x8, the
# disassembly of conda-forge's linux-64 and win-64 build 102). Its X64_INTEL_HASWELL build (302)
# stores AVX2|FMA (0x6); GENERIC and the ARMV8A targets store nothing.
X64_INTEL_CORE_FEATURES = FEATURE_SSE3
X64_ABOVE_CORE = FEATURE_AVX | FEATURE_AVX2 | FEATURE_FMA

MACHINE_ARCH: dict[str, Arch] = {
    "x86_64": "x86_64",
    "amd64": "x86_64",
    "arm64": "arm64",
    "aarch64": "arm64",
}

# The library as auditwheel (libblasfeo-<hash>.so.0), delvewheel (blasfeo-<hash>.dll) and
# repair_macos_wheel.py (libblasfeo.0.dylib) bundle it; not libblasfeo_ref or other look-alikes.
BUNDLED_NAME = re.compile(
    r"(?:lib)?blasfeo(?:-[0-9a-f]+)?(?:\.\d+)*\.(?:so(?:\.\d+)*|dylib|dll)", re.IGNORECASE
)

# Windows LoadLibraryEx flags for the bundled DLL: LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR (0x100), the
# DLL's own directory, where delvewheel puts the runtime DLLs it renamed, plus
# LOAD_LIBRARY_SEARCH_DEFAULT_DIRS (0x1000), the system directories. Ignored elsewhere.
WINDOWS_LOAD_FLAGS = 0x00000100 | 0x00001000


class BlasfeoCheckError(RuntimeError):
    """Base of every failure of this check."""


class UnsupportedArchitectureError(BlasfeoCheckError):
    """The machine is neither x86-64 nor arm64."""


class UnsupportedInputError(BlasfeoCheckError):
    """The path is neither a wheel file nor a directory."""


class NoBundledBlasfeoError(BlasfeoCheckError):
    """The wheel or package directory bundles no libblasfeo."""


class MultipleBundledBlasfeoError(BlasfeoCheckError):
    """The wheel or package directory bundles more than one libblasfeo."""


class FeatureQueryUnavailableError(BlasfeoCheckError):
    """The bundled library does not export blasfeo_processor_library_features."""


class WrongMicroarchitectureError(BlasfeoCheckError):
    """The bundled library is not the build the architecture's wheels must carry."""


def normalize_arch(machine: str) -> Arch:
    """The architecture of a `platform.machine()` name.

    Args:
        machine: e.g. `x86_64`, `AMD64` (Windows), `arm64` (macOS), `aarch64` (Linux).

    Returns:
        `x86_64` or `arm64`.

    Raises:
        UnsupportedArchitectureError: any other machine.
    """
    try:
        return MACHINE_ARCH[machine.lower()]
    except KeyError:
        raise UnsupportedArchitectureError(f"no wheel is built for machine {machine!r}") from None


def feature_names(features: int) -> str:
    """The flags set in `features`, by their header names, space separated (`none` if none)."""
    names = [name for flag, name in FEATURE_NAMES if features & flag]
    return " ".join(names) if names else "none"


def judge(arch: Arch, features: int) -> str:
    """Accept or refuse the library features of the bundled libblasfeo for an architecture.

    Args:
        arch: the wheel's architecture.
        features: what `blasfeo_processor_library_features` reports.

    Returns:
        The one-line report of an accepted library.

    Raises:
        WrongMicroarchitectureError: on x86-64, a library that is not the X64_INTEL_CORE build.
    """
    described = f"{feature_names(features)} (0x{features:04x})"
    if arch == "arm64":
        return f"arm64: libblasfeo compiled for {described}"
    if features & X64_ABOVE_CORE:
        raise WrongMicroarchitectureError(
            f"x86_64: libblasfeo compiled for {described}, needs "
            f"{feature_names(features & X64_ABOVE_CORE)}: not the X64_INTEL_CORE build"
        )
    if features != X64_INTEL_CORE_FEATURES:
        raise WrongMicroarchitectureError(
            f"x86_64: libblasfeo compiled for {described}, X64_INTEL_CORE reports "
            f"{feature_names(X64_INTEL_CORE_FEATURES)} alone"
        )
    return f"x86_64: libblasfeo compiled for {described}: the X64_INTEL_CORE build"


def select_bundled(names: Iterable[str]) -> str:
    """The one name among `names` (POSIX relative paths) that is a bundled libblasfeo.

    Raises:
        NoBundledBlasfeoError: none is.
        MultipleBundledBlasfeoError: more than one is.
    """
    found = sorted(name for name in names if BUNDLED_NAME.fullmatch(PurePosixPath(name).name))
    if not found:
        raise NoBundledBlasfeoError("no libblasfeo is bundled")
    if len(found) > 1:
        raise MultipleBundledBlasfeoError(f"{len(found)} libblasfeo copies are bundled: {found}")
    return found[0]


def bundled_library(source: Path, work: Path) -> Path:
    """The bundled libblasfeo of a wheel (extracted under `work`) or of a package directory.

    From a wheel the whole directory holding the library is extracted: delvewheel rewrites the
    imports of a bundled DLL to the renamed runtime DLLs it puts next to it.

    Args:
        source: a `.whl` file, or a directory such as site-packages of an installed wheel.
        work: where a wheel's library and its siblings are extracted to.

    Returns:
        The path of the library file.

    Raises:
        UnsupportedInputError: `source` is neither a wheel file nor a directory.
        NoBundledBlasfeoError: no libblasfeo is bundled.
        MultipleBundledBlasfeoError: more than one is.
    """
    if source.is_dir():
        # A bundled copy is a regular file; symlinks to it (lib/libblasfeo.0.dylib) are aliases.
        files = (p for p in source.rglob("*") if p.is_file() and not p.is_symlink())
        return source / select_bundled(p.relative_to(source).as_posix() for p in files)
    if source.is_file() and source.suffix == ".whl":
        with zipfile.ZipFile(source) as wheel:
            names = wheel.namelist()
            member = select_bundled(names)
            directory = PurePosixPath(member).parent
            wheel.extractall(work, [n for n in names if PurePosixPath(n).parent == directory])
            return work / member
    raise UnsupportedInputError(f"{source} is neither a wheel file nor a directory")


def library_features(library: Path) -> int:
    """What the library at `library` reports through `blasfeo_processor_library_features`.

    Raises:
        FeatureQueryUnavailableError: the library does not export it.
    """
    # Absolute: LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR needs a fully qualified path.
    loaded = ctypes.CDLL(str(library.resolve()), winmode=WINDOWS_LOAD_FLAGS)
    try:
        query = loaded.blasfeo_processor_library_features
    except AttributeError:
        raise FeatureQueryUnavailableError(
            f"{library} does not export blasfeo_processor_library_features"
        ) from None
    query.argtypes = [ctypes.POINTER(ctypes.c_int)]
    query.restype = None
    features = ctypes.c_int(0)
    query(ctypes.byref(features))
    return features.value


def check(source: Path, arch: Arch, work: Path) -> str:
    """Find, load and judge the bundled libblasfeo of `source`; the report line if accepted."""
    library = bundled_library(source, work)
    print(f"bundled libblasfeo: {library}")
    return judge(arch, library_features(library))


def main(argv: list[str]) -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("source", type=Path, help="repaired wheel, or installed package directory")
    parser.add_argument(
        "--arch",
        choices=sorted(set(MACHINE_ARCH.values())),
        help="architecture to judge for (default: this machine's; the library must load here)",
    )
    # Not a TemporaryDirectory: Windows cannot delete a DLL this process still has loaded.
    parser.add_argument(
        "--work-dir", type=Path, required=True, help="where a wheel's library is extracted to"
    )
    args = parser.parse_args(argv)
    arch: Arch = args.arch or normalize_arch(platform.machine())
    args.work_dir.mkdir(parents=True, exist_ok=True)
    print(check(args.source, arch, args.work_dir))


if __name__ == "__main__":
    try:
        main(sys.argv[1:])
    except BlasfeoCheckError as error:
        sys.exit(f"check_wheel_blasfeo: {type(error).__name__}: {error}")

"""Build the native C++ stack the bindings link against: the one path CI and the dev env share.

Layout under `--root` (CI: the workspace; default: `.native/<triplet>` of the host, gitignored):

    ws/src/      tesseract, trajopt, tesseract_planning, ... from dependencies.rosinstall
    ws/install/  the colcon install; this is TESSERACT_CPP_PREFIX
    vcpkg/       vcpkg checkout; vcpkg/installed/<triplet> holds the third-party libraries

Stages (`sources`, `vcpkg`, `colcon`, or `all`) each record a content-addressed identity next to
their output: the hash of every input (rosinstall, declarations, overlays, triplet, this script),
the tool versions and the identity of the stage before. A stage whose recorded identity equals
the current one is skipped.

trajopt builds PIQP with BLASFEO, so the stack's PIQP has the `sparse_multistage` KKT solvers.
BLASFEO is libblasfeo from the locked `blasfeo` pixi env, handed over by path (`--blasfeo-prefix`,
that env's prefix); `colcon`, `all` and `exec` refuse to run without it.

Example:
    ```bash
    BLASFEO_PREFIX="$(pixi run --locked -e blasfeo 'echo $CONDA_PREFIX')"
    python scripts/native_stack.py all --libomp-prefix "$CONDA_PREFIX" --blasfeo-prefix "$BLASFEO_PREFIX"
    python scripts/native_stack.py exec --libomp-prefix "$CONDA_PREFIX" --blasfeo-prefix "$BLASFEO_PREFIX" -- pip install -e . --no-build-isolation
    ```
"""

import argparse
import hashlib
import json
import os
import platform
import shutil
import subprocess
import sys
import tomllib
from dataclasses import dataclass
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
ROSINSTALL = REPO / "dependencies.rosinstall"
DECLARATIONS = REPO / "scripts" / "native_stack.toml"
WORKFLOWS = REPO / ".github" / "workflows"
TRIPLET_OVERLAYS = WORKFLOWS / "vcpkg_triplets"
PORT_OVERLAYS = WORKFLOWS / "vcpkg_overlays"
PORT_OVERLAYS_WINDOWS = WORKFLOWS / "vcpkg_overlays_windows"
# Ports every platform overrides, searched before the platform's own overlays.
PORT_OVERLAYS_COMMON = WORKFLOWS / "vcpkg_overlays_common"
IDENTITY_FILE = ".native-stack-identity.json"
# Deployment target of the vcpkg_triplets osx triplets, the colcon build and the bindings (macOS
# release); repair_macos_wheel.py tags the wheel with it.
OSX_DEPLOYMENT_TARGET = "12.0"
# Apple's libtool builds static archives (CMake's CMAKE_LIBTOOL); GNU libtool, which the autotools
# ports need for libtoolize, must not shadow it on PATH.
APPLE_LIBTOOL = Path("/usr/bin/libtool")
# Linux builds two colcon packages at a time, each with every core: four at once peak past a
# 16 GB runner.
LINUX_COLCON_WORKERS = "2"
# Upstream headers use std::runtime_error without <stdexcept>; the distro Boost pulled it in
# transitively, vcpkg's does not (tesseract-robotics/tesseract_planning#802).
LINUX_CXXFLAGS = "-include stdexcept"
# Coal and its tesseract contact-manager plugin, as the 0.36 reference build: no
# Python interface, tests, docs or qhull; no hpp-fcl compatibility headers; no plugin benchmarks.
# Traversal statistics on: the plugin reads coal's BV-test counters (coal/traversal_stats.h,
# coal-library/coal#919) and refuses to build against a coal that does not count.
# Coal finds its jrl-cmakemodules as the colcon package of that name (dependencies.rosinstall).
# Per package, through a colcon meta file (colcon appends a package's meta cmake-args to the
# command line's), so the other packages configure exactly as on public main.
PACKAGE_CMAKE_ARGS: dict[str, tuple[str, ...]] = {
    "coal": (
        "-DBUILD_PYTHON_INTERFACE=OFF",
        "-DBUILD_TESTING=OFF",
        "-DINSTALL_DOCUMENTATION=OFF",
        "-DCOAL_HAS_QHULL=OFF",
        "-DCOAL_BACKWARD_COMPATIBILITY_WITH_HPP_FCL=OFF",
        "-DCOAL_ENABLE_TRAVERSAL_STATS=ON",
    ),
    "tesseract_collision_coal": ("-DTESSERACT_ENABLE_BENCHMARKING=OFF",),
}
COLCON_META = "colcon.meta"
# The plugin loaders' compiled-in default search path. Left at its default, the install's lib
# directory is baked into libtesseract_{collision,kinematics,visualization,task_composer}, and
# repair_macos_wheel.py refuses them: on the build host that directory exists and every factory
# would load a second copy of the stack from it. The wheel loads its factories by path through the
# binding's anchors, so the default names a placeholder (the one the env-lib repair writes into the
# bundled task composer YAML), not a directory. Needs tesseract and tesseract_planning that take
# these from -D (tesseract c2c50332 and tesseract_planning 719de13c, dependencies.rosinstall).
PLUGIN_PATH_PLACEHOLDER = "@PLUGIN_PATH@"
PLUGIN_PATH_VARIABLES = (
    "TESSERACT_CONTACT_MANAGERS_PLUGIN_PATH",
    "TESSERACT_KINEMATICS_PLUGIN_PATH",
    "TESSERACT_VISUALIZATION_PLUGIN_PATH",
    "TESSERACT_TASK_COMPOSER_PLUGIN_PATH",
)
# macOS: find_package/find_library/find_path search vcpkg's prefix and the stack's, not Homebrew's,
# so an optional dependency vcpkg does not provide is absent rather than a Homebrew library no wheel
# can bundle. Observed: without it tesseract's tinyvdb finds /opt/homebrew/lib/libblosc.dylib
# (find_library through the PATH-derived prefix /opt/homebrew); with it BLOSC_LIBRARY is NOTFOUND.
# Tools are untouched: find_program still searches PATH directories (with it, colcon's configure
# found /opt/homebrew/bin/dot), so CI's Homebrew ninja, cmake and pkg-config keep working, and
# libomp is passed by path (openmp_args).
MACOS_IGNORED_PREFIXES = ("/opt/homebrew", "/usr/local")
# BLASFEO inside a conda prefix: conda-forge's Windows packages install under Library/.
WINDOWS_CONDA_LIBRARY = "Library"
# The BLASFEO install trajopt's PIQP needs, relative to its root. blasfeo_target.h names the
# kernel target the library was built for (X64_INTEL_CORE, ARMV8A_APPLE_M1, ...).
BLASFEO_TARGET_HEADER = Path("include") / "blasfeo_target.h"
BLASFEO_CONFIG_DIR = Path("share") / "cmake" / "blasfeo"
BLASFEO_CONFIG = BLASFEO_CONFIG_DIR / "blasfeoConfig.cmake"
# The library the consumers link, by OS (on Windows the import library; the DLL is under bin/).
BLASFEO_LINK_LIBRARY = {
    "linux": Path("lib") / "libblasfeo.so",
    "osx": Path("lib") / "libblasfeo.dylib",
    "windows": Path("lib") / "blasfeo.lib",
}
BLASFEO_WINDOWS_DLL = Path("bin") / "blasfeo.dll"
# Linux: the directory under the build root that offers the loader libblasfeo and nothing else.
BLASFEO_LINUX_RUNTIME = "blasfeo_runtime"


class NativeStackError(RuntimeError):
    """Base of every failure of this script."""


class UnsupportedTripletError(NativeStackError):
    """The vcpkg triplet is not one of the platforms the stack is built for."""


class MissingToolError(NativeStackError):
    """A required build tool is not on PATH."""


class MissingInputError(NativeStackError):
    """A file or directory a stage needs does not exist (an earlier stage has not run)."""


class VcpkgCheckoutMismatchError(NativeStackError):
    """The vcpkg checkout under the root is not at the declared revision."""


class CommandFailedError(NativeStackError):
    """A subprocess exited non-zero."""


class MissingBlasfeoPrefixError(NativeStackError):
    """No --blasfeo-prefix: the stack's PIQP is always built with BLASFEO (sparse_multistage)."""


class InvalidBlasfeoPrefixError(NativeStackError):
    """The --blasfeo-prefix does not hold BLASFEO's header, library and CMake config."""


@dataclass(frozen=True)
class Host:
    """The operating system a triplet builds for."""

    name: str  # "linux", "osx" or "windows"

    @staticmethod
    def of_triplet(triplet: str) -> "Host":
        for name in ("linux", "osx", "windows"):
            if f"-{name}" in triplet:
                return Host(name)
        raise UnsupportedTripletError(f"unsupported triplet {triplet!r}")


def host_triplet() -> str:
    """The triplet of the machine running this script."""
    arch = {"arm64": "arm64", "aarch64": "arm64", "x86_64": "x64", "amd64": "x64"}[
        platform.machine().lower()
    ]
    if sys.platform == "darwin":
        return f"{arch}-osx-dynamic-release"
    if sys.platform.startswith("linux"):
        return f"{arch}-linux-dynamic-release"
    if sys.platform == "win32":
        return f"{arch}-windows-release"
    raise UnsupportedTripletError(f"unsupported platform {sys.platform!r}")


@dataclass(frozen=True)
class Stack:
    """One build of the native stack: a triplet built under a root."""

    triplet: str
    root: Path
    binary_cache: Path
    libomp_prefix: Path | None
    # None: the sources and vcpkg stages, which need no BLASFEO; blasfeo_root() refuses it.
    blasfeo_prefix: Path | None = None

    @property
    def host(self) -> Host:
        return Host.of_triplet(self.triplet)

    @property
    def src(self) -> Path:
        return self.root / "ws" / "src"

    @property
    def install(self) -> Path:
        """TESSERACT_CPP_PREFIX."""
        return self.root / "ws" / "install"

    @property
    def colcon_meta(self) -> Path:
        """Per-package colcon arguments (PACKAGE_CMAKE_ARGS), written by the colcon stage."""
        return self.root / "ws" / COLCON_META

    @property
    def vcpkg_root(self) -> Path:
        return self.root / "vcpkg"

    @property
    def vcpkg_prefix(self) -> Path:
        return self.vcpkg_root / "installed" / self.triplet

    def vcpkg_exe(self) -> Path:
        return self.vcpkg_root / ("vcpkg.exe" if self.host.name == "windows" else "vcpkg")

    def planning_port_overlays(self) -> Path:
        return self.src / "tesseract_planning" / ".github" / "workflows" / "vcpkg_overlays"

    def toolchain_env(self) -> dict[str, str]:
        """PATH for the build tools: on macOS Apple's libtool stays ahead of GNU libtool."""
        if self.host.name != "osx":
            return {}
        shims = self.root / "shims"
        shims.mkdir(parents=True, exist_ok=True)
        link = shims / "libtool"
        if not link.is_symlink():
            link.symlink_to(APPLE_LIBTOOL)
        return {"PATH": prepend(str(shims), os.environ.get("PATH"))}

    def deployment_target_env(self) -> dict[str, str]:
        """MACOSX_DEPLOYMENT_TARGET for every compiler and CMake configure a build starts.

        A -DCMAKE_OSX_DEPLOYMENT_TARGET reaches only the top-level projects. trajopt builds
        osqp, OsqpEigen, piqp and qpOASES through ExternalProject_Add, which does not forward
        it; their configure takes the target from this variable, and without it they were
        built for the host's macOS.
        """
        if self.host.name != "osx":
            return {}
        return {"MACOSX_DEPLOYMENT_TARGET": OSX_DEPLOYMENT_TARGET}

    def blasfeo_root(self) -> Path:
        """BLASFEO's install root in --blasfeo-prefix: the prefix, or its Library on Windows.

        Raises:
            MissingBlasfeoPrefixError: No --blasfeo-prefix was given.
            InvalidBlasfeoPrefixError: The root lacks the header, library or CMake config.
        """
        if self.blasfeo_prefix is None:
            raise MissingBlasfeoPrefixError(
                "--blasfeo-prefix is required: trajopt's PIQP is built with BLASFEO "
                "(sparse_multistage). Pass the blasfeo pixi env's prefix: "
                "pixi run --locked -e blasfeo 'echo $CONDA_PREFIX'"
            )
        windows = self.host.name == "windows"
        root = self.blasfeo_prefix / WINDOWS_CONDA_LIBRARY if windows else self.blasfeo_prefix
        missing = [p.as_posix() for p in self.blasfeo_files() if not (root / p).is_file()]
        if missing:
            raise InvalidBlasfeoPrefixError(
                f"{root} holds no BLASFEO (missing {', '.join(missing)}); --blasfeo-prefix is "
                "the prefix of the blasfeo pixi env (pixi install -e blasfeo)"
            )
        return root

    def blasfeo_files(self) -> list[Path]:
        """The files of a BLASFEO install the stack builds against, relative to its root."""
        files = [BLASFEO_TARGET_HEADER, BLASFEO_LINK_LIBRARY[self.host.name], BLASFEO_CONFIG]
        if self.host.name == "windows":
            files.append(BLASFEO_WINDOWS_DLL)
        return files

    def blasfeo_config_dir(self) -> Path:
        """blasfeo_DIR: the directory of BLASFEO's blasfeoConfig.cmake."""
        return self.blasfeo_root() / BLASFEO_CONFIG_DIR

    def blasfeo_runtime_dir(self) -> Path:
        """The directory the dynamic loader finds libblasfeo in (Windows: the DLL's bin).

        On Linux the env's lib/ also holds conda's libgomp and libgcc_s, which libblasfeo's
        package depends on; on the loader path they would come before the system's, which the
        stack is linked against. The loader gets a directory of links to libblasfeo alone, as
        the shims directory gives the build Apple's libtool alone.
        """
        root = self.blasfeo_root()
        if self.host.name == "windows":
            return root / "bin"
        if self.host.name != "linux":
            return root / "lib"
        runtime = self.root / BLASFEO_LINUX_RUNTIME
        runtime.mkdir(parents=True, exist_ok=True)
        for library in (root / "lib").glob("libblasfeo.so*"):
            link = runtime / library.name
            if link.is_symlink() and link.readlink() != library:
                link.unlink()
            if not link.is_symlink():
                link.symlink_to(library)
        return runtime

    def runtime_library_env(self) -> dict[str, str]:
        """Library search path entries for a process that loads the stack's shared libraries.

        BLASFEO's directory comes after the stack's (see blasfeo_runtime_dir for Linux).
        """
        blasfeo = str(self.blasfeo_runtime_dir())
        libs = os.pathsep.join([str(self.vcpkg_prefix / "lib"), str(self.install / "lib"), blasfeo])
        if self.host.name == "linux":
            return {"LD_LIBRARY_PATH": prepend(libs, os.environ.get("LD_LIBRARY_PATH"))}
        if self.host.name == "osx":
            return {"DYLD_LIBRARY_PATH": prepend(libs, os.environ.get("DYLD_LIBRARY_PATH"))}
        bins = os.pathsep.join([str(self.vcpkg_prefix / "bin"), str(self.install / "bin"), blasfeo])
        return {"PATH": os.environ["PATH"] + os.pathsep + bins}

    def binding_env(self) -> dict[str, str]:
        """Environment `pip install .` needs to build the bindings against this stack."""
        env = {
            "TESSERACT_CPP_PREFIX": str(self.install),
            "CMAKE_PREFIX_PATH": os.pathsep.join([str(self.install), str(self.vcpkg_prefix)]),
            "CMAKE_POLICY_VERSION_MINIMUM": "3.5",
            # CMakeLists.txt appends it to the extensions' RPATH, so the editable install runs
            # without a library search path.
            "TESSERACT_DEV_RPATH": str(self.vcpkg_prefix / "lib"),
            **self.runtime_library_env(),
            # scikit-build-core also tags the wheel from it.
            **self.deployment_target_env(),
        }
        cmake_args: list[str] = []
        if self.host.name == "osx":
            # descartes_light's exported config needs OpenMP; point it at libomp as colcon does.
            omp = self.openmp_args(prefix="-D")
            cmake_args += [f"-DCMAKE_OSX_DEPLOYMENT_TARGET={OSX_DEPLOYMENT_TARGET}", *omp]
        # trajopt_sqp's config finds PIQP's, which find_dependency()s BLASFEO. As a path, not on
        # CMAKE_PREFIX_PATH: the conda prefix would offer every other package it holds too.
        # POSIX separators: scikit-build-core splits CMAKE_ARGS with shlex's POSIX rules, which
        # would eat a Windows path's backslashes.
        cmake_args.append(f"-Dblasfeo_DIR={self.blasfeo_config_dir().as_posix()}")
        env["CMAKE_ARGS"] = " ".join(f'"{arg}"' if " " in arg else arg for arg in cmake_args)
        return env

    def openmp_args(self, prefix: str) -> list[str]:
        """CMake OpenMP definitions for Apple clang with an external libomp."""
        if self.libomp_prefix is None:
            raise MissingInputError("--libomp-prefix is required to build for macOS")
        include = self.libomp_prefix / "include"
        library = self.libomp_prefix / "lib" / "libomp.dylib"
        for path in (include / "omp.h", library):
            if not path.exists():
                raise MissingInputError(f"{path} does not exist (libomp prefix)")
        return [
            f"{prefix}OpenMP_CXX_INCLUDE_DIR={include}",
            f"{prefix}OpenMP_C_INCLUDE_DIR={include}",
            f"{prefix}OpenMP_CXX_LIB_NAMES=libomp",
            f"{prefix}OpenMP_C_LIB_NAMES=libomp",
            f"{prefix}OpenMP_CXX_FLAGS=-Xpreprocessor -fopenmp",
            f"{prefix}OpenMP_C_FLAGS=-Xpreprocessor -fopenmp",
            f"{prefix}OpenMP_libomp_LIBRARY={library}",
        ]


def prepend(entries: str, existing: str | None) -> str:
    return entries if not existing else entries + os.pathsep + existing


def require_tool(name: str) -> str:
    found = shutil.which(name)
    if found is None:
        raise MissingToolError(f"{name} is not on PATH")
    return found


def run(args: list[str], env: dict[str, str] | None = None, cwd: Path | None = None) -> None:
    """Run a command with `env` merged over the process environment, failing loudly."""
    print("+", " ".join(args), flush=True)
    merged = {**os.environ, **(env or {})}
    result = subprocess.run(args, env=merged, cwd=cwd)
    if result.returncode:
        raise CommandFailedError(f"{args[0]} exited with {result.returncode}")


def tool_version(*args: str) -> str:
    """First line a tool prints for its version (stdout and stderr; cl prints on stderr)."""
    require_tool(args[0])
    out = subprocess.run(args, capture_output=True, text=True, check=False)
    lines = (out.stdout + out.stderr).strip().splitlines()
    return lines[0] if lines else ""


def digest_paths(*paths: Path) -> str:
    """SHA-256 over the relative names and bytes of files and directories (recursive, sorted)."""
    sha = hashlib.sha256()
    for path in paths:
        if not path.exists():
            raise MissingInputError(f"{path} does not exist")
        files = sorted(p for p in path.rglob("*") if p.is_file()) if path.is_dir() else [path]
        for file in files:
            sha.update(file.relative_to(REPO).as_posix().encode())
            sha.update(file.read_bytes())
    return sha.hexdigest()


def declarations() -> dict:
    return tomllib.loads(DECLARATIONS.read_text())


def compiler_version(host: Host) -> str:
    return tool_version("cl") if host.name == "windows" else tool_version("c++", "--version")


def sources_identity() -> dict[str, str]:
    return {"rosinstall": digest_paths(ROSINSTALL)}


def vcpkg_identity(stack: Stack) -> dict[str, str]:
    overlays = [
        PORT_OVERLAYS_COMMON,
        PORT_OVERLAYS_WINDOWS if stack.host.name == "windows" else PORT_OVERLAYS,
    ]
    if stack.host.name != "windows":
        overlays.append(TRIPLET_OVERLAYS)
    return {
        **sources_identity(),
        "triplet": stack.triplet,
        "declarations": digest_paths(DECLARATIONS),
        "overlays": digest_paths(*overlays),
        "script": digest_paths(Path(__file__).resolve()),
        "compiler": compiler_version(stack.host),
        "cmake": tool_version("cmake", "--version"),
    }


def blasfeo_identity(stack: Stack) -> str:
    """The BLASFEO the colcon stage builds PIQP against: its root and the bytes it builds with.

    The bytes are the target header (the kernel target: X64_INTEL_CORE vs HASWELL), the
    libraries and every file of the CMake config dir; another build of BLASFEO changes at least
    one. The root is in it too: PIQP's install and the consumers' caches record the path.
    vcpkg builds nothing against BLASFEO, so only the colcon stage depends on it.
    """
    root = stack.blasfeo_root()
    config = sorted(p for p in (root / BLASFEO_CONFIG_DIR).rglob("*") if p.is_file())
    files = sorted({root / p for p in stack.blasfeo_files()} | set(config))
    sha = hashlib.sha256()
    for file in files:
        sha.update(file.relative_to(root).as_posix().encode())
        sha.update(file.read_bytes())
    return f"{root.as_posix()} sha256:{sha.hexdigest()}"


def colcon_identity(stack: Stack) -> dict[str, str]:
    return {
        "blasfeo": blasfeo_identity(stack),
        **vcpkg_identity(stack),
        "ninja": tool_version("ninja", "--version"),
        "vcpkg_installed": json.dumps(read_identity(stack.vcpkg_prefix.parent), sort_keys=True),
    }


def read_identity(directory: Path) -> dict[str, str] | None:
    file = directory / IDENTITY_FILE
    return json.loads(file.read_text()) if file.is_file() else None


def write_identity(directory: Path, identity: dict[str, str]) -> None:
    (directory / IDENTITY_FILE).write_text(json.dumps(identity, indent=2, sort_keys=True) + "\n")


def fetch_sources(stack: Stack) -> None:
    """`vcs import` dependencies.rosinstall into a fresh ws/src."""
    # vcs import cannot move a checkout to another repository: a changed rosinstall starts clean.
    if stack.src.exists():
        shutil.rmtree(stack.src)
    stack.src.mkdir(parents=True)
    run([require_tool("vcs"), "import", "--input", str(ROSINSTALL), str(stack.src)])


def ensure_vcpkg(stack: Stack, revision: str, repository: str) -> None:
    """Clone vcpkg at the declared release tag and bootstrap it."""
    root = stack.vcpkg_root
    if not root.exists():
        run(
            [
                require_tool("git"),
                "clone",
                "--depth",
                "1",
                "--branch",
                revision,
                repository,
                str(root),
            ]
        )
    else:
        described = subprocess.run(
            ["git", "-C", str(root), "describe", "--tags", "--exact-match"],
            capture_output=True,
            text=True,
        ).stdout.strip()
        if described != revision:
            raise VcpkgCheckoutMismatchError(f"{root} is at {described!r}, declared {revision!r}")
    if not stack.vcpkg_exe().exists():
        script = "bootstrap-vcpkg.bat" if stack.host.name == "windows" else "bootstrap-vcpkg.sh"
        run([str(root / script), "-disableMetrics"], cwd=root)


def build_vcpkg(stack: Stack) -> None:
    """Install the declared vcpkg packages for the triplet, with the repo's overlays."""
    config = declarations()["vcpkg"]
    if not stack.planning_port_overlays().is_dir():
        raise MissingInputError(f"{stack.planning_port_overlays()}: run the sources stage first")
    ensure_vcpkg(stack, config["revision"], config["repository"])
    stack.binary_cache.mkdir(parents=True, exist_ok=True)
    args = [str(stack.vcpkg_exe()), "install", "--triplet", stack.triplet, "--clean-after-build"]
    args.append(f"--overlay-ports={PORT_OVERLAYS_COMMON}")
    if stack.host.name == "windows":
        args.append(f"--overlay-ports={PORT_OVERLAYS_WINDOWS}")
    else:
        args += [f"--overlay-triplets={TRIPLET_OVERLAYS}", f"--overlay-ports={PORT_OVERLAYS}"]
    args.append(f"--overlay-ports={stack.planning_port_overlays()}")
    args += config["packages"]
    env = {
        **stack.toolchain_env(),
        "VCPKG_ROOT": str(stack.vcpkg_root),
        "VCPKG_DEFAULT_BINARY_CACHE": str(stack.binary_cache),
        "VCPKG_DISABLE_METRICS": "1",
    }
    if stack.host.name == "linux":
        # vcpkg ships no prebuilt tools for arm64 Linux; use the system cmake and ninja.
        env["VCPKG_FORCE_SYSTEM_BINARIES"] = "1"
    run(args, env=env, cwd=stack.vcpkg_root)


def colcon_command(stack: Stack) -> tuple[list[str], dict[str, str]]:
    """The colcon invocation and environment of the stack's platform."""
    host = stack.host.name
    env = {
        "CMAKE_PREFIX_PATH": str(stack.vcpkg_prefix),
        **stack.toolchain_env(),
        **stack.runtime_library_env(),
        **stack.deployment_target_env(),
    }
    ignore = ["tesseract_examples", "gtest"]
    cmake_args = [
        "-GNinja",
        "-DCMAKE_BUILD_TYPE=Release",
        "-DCMAKE_C_COMPILER_LAUNCHER=ccache",
        "-DCMAKE_CXX_COMPILER_LAUNCHER=ccache",
        "-DTESSERACT_ENABLE_EXAMPLES=OFF",
        "-DTESSERACT_PLUGIN_FACTORY_CALLBACKS=ON",
        "-DTESSERACT_BUILD_TRAJOPT_IFOPT=ON",
        "-DTESSERACT_BUILD_TOPPRA=ON",
        "-DCMAKE_POLICY_VERSION_MINIMUM=3.5",
        *(f"-D{variable}={PLUGIN_PATH_PLACEHOLDER}" for variable in PLUGIN_PATH_VARIABLES),
        # trajopt builds PIQP with BLASFEO, given by path; trajopt_sco and trajopt_sqp find
        # PIQP's installed config, which find_dependency()s BLASFEO through blasfeo_DIR. The
        # conda prefix stays off CMAKE_PREFIX_PATH. POSIX separators: trajopt forwards the root
        # to PIQP's ExternalProject, where a backslash would be read as an escape.
        f"-DTRAJOPT_PIQP_BLASFEO_ROOT={stack.blasfeo_root().as_posix()}",
        f"-Dblasfeo_DIR={stack.blasfeo_config_dir().as_posix()}",
    ]
    extra: list[str] = []
    if host == "linux":
        env["CXXFLAGS"] = LINUX_CXXFLAGS
        extra += ["--parallel-workers", LINUX_COLCON_WORKERS]
        cmake_args += ["-DBUILD_IPOPT=OFF", "-DBUILD_SNOPT=OFF", "-DTESSERACT_ENABLE_TESTING=OFF"]
    elif host == "osx":
        ignore = ["tesseract_examples", "ifopt", "vhacd"]
        cmake_args += [
            "-DINSTALL_OMPL=OFF",
            "-DINSTALL_OMPL_TAG=master",
            "-DBUILD_IPOPT=OFF",
            "-DBUILD_SNOPT=OFF",
            "-DBUILD_SHARED_LIBS=ON",
            "-DVCPKG_APPLOCAL_DEPS=OFF",
            "-DTESSERACT_ENABLE_TESTING=OFF",
            f"-DCMAKE_OSX_DEPLOYMENT_TARGET={OSX_DEPLOYMENT_TARGET}",
            f"-DCMAKE_IGNORE_PREFIX_PATH={';'.join(MACOS_IGNORED_PREFIXES)}",
            *stack.openmp_args(prefix="-D"),
            f"-Dtcmalloc_minimal_LIBRARY={stack.vcpkg_prefix / 'lib' / 'libtcmalloc_minimal.dylib'}",
        ]
    else:
        env["CC"] = "cl"
        env["CXX"] = "cl"
        cmake_args += ["-DVCPKG_APPLOCAL_DEPS=OFF"]
    args = [
        require_tool("colcon"),
        "build",
        "--merge-install",
        *extra,
        "--cmake-force-configure",
        "--packages-ignore",
        *ignore,
        "--event-handlers",
        "console_cohesion+",
        "--metas",
        str(stack.colcon_meta),
        "--cmake-args",
        *cmake_args,
    ]
    return args, env


def build_colcon(stack: Stack) -> None:
    if not stack.vcpkg_prefix.is_dir():
        raise MissingInputError(f"{stack.vcpkg_prefix}: run the vcpkg stage first")
    if not stack.src.is_dir():
        raise MissingInputError(f"{stack.src}: run the sources stage first")
    args, env = colcon_command(stack)
    meta = {"names": {name: {"cmake-args": list(a)} for name, a in PACKAGE_CMAKE_ARGS.items()}}
    stack.colcon_meta.write_text(json.dumps(meta, indent=2, sort_keys=True) + "\n")
    run(args, env=env, cwd=stack.root / "ws")


def stage(name: str, stack: Stack) -> None:
    """Run one stage unless its recorded identity equals the current one."""
    if name == "sources":
        directory, identity, build = stack.src, sources_identity(), fetch_sources
    elif name == "vcpkg":
        directory, identity, build = stack.vcpkg_prefix.parent, vcpkg_identity(stack), build_vcpkg
    else:
        directory, identity, build = stack.install, colcon_identity(stack), build_colcon
    recorded = read_identity(directory)
    if recorded == identity:
        print(f"{name}: up to date ({directory})")
        return
    if name == "colcon" and recorded is not None and recorded.get("blasfeo") != identity["blasfeo"]:
        # trajopt's piqp package uses an installed PIQP when it finds one (and refuses one built
        # without the given BLASFEO), so the PIQP of the earlier build must go: start clean.
        for stale in (stack.root / "ws" / "build", stack.install):
            if stale.exists():
                print(f"colcon: BLASFEO changed, removing {stale}", flush=True)
                shutil.rmtree(stale)
    build(stack)
    write_identity(directory, identity)


def build_stack(args: argparse.Namespace) -> Stack:
    triplet = args.triplet or host_triplet()
    root = (args.root or REPO / ".native" / triplet).resolve()
    if args.blasfeo_prefix == "":
        # A pixi task's `$(...)` that printed nothing; Path("") would be the working directory.
        raise MissingBlasfeoPrefixError("--blasfeo-prefix is empty")
    return Stack(
        triplet=triplet,
        root=root,
        binary_cache=(args.binary_cache or root / "vcpkg_cache").resolve(),
        libomp_prefix=args.libomp_prefix,
        blasfeo_prefix=Path(args.blasfeo_prefix).resolve() if args.blasfeo_prefix else None,
    )


def main(argv: list[str]) -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawTextHelpFormatter
    )
    parser.add_argument(
        "command", choices=("sources", "vcpkg", "colcon", "all", "github-env", "exec")
    )
    parser.add_argument("--triplet", help="vcpkg triplet (default: this machine's)")
    parser.add_argument("--root", type=Path, help="build root (default: <repo>/.native/<triplet>)")
    parser.add_argument(
        "--binary-cache", type=Path, help="vcpkg binary cache (default: <root>/vcpkg_cache)"
    )
    parser.add_argument(
        "--libomp-prefix",
        type=Path,
        help="macOS: prefix holding include/omp.h and lib/libomp.dylib",
    )
    parser.add_argument(
        "--blasfeo-prefix",
        help="the blasfeo pixi env's prefix (colcon, all and exec need it); BLASFEO is in it, "
        "under Library on Windows",
    )
    parser.add_argument("rest", nargs="*", help="exec: the command, after --")
    args = parser.parse_args(argv)
    if args.command == "github-env":
        # Newline-terminated with LF on every OS: a CR would end up in the variable's value.
        with Path(os.environ["GITHUB_ENV"]).open("a", newline="\n") as env_file:
            env_file.write(f"VCPKG_REVISION={declarations()['vcpkg']['revision']}\n")
        return
    stack = build_stack(args)
    if args.command in ("colcon", "all", "exec"):
        # Before any stage: `all` would otherwise fetch the sources and build vcpkg first.
        stack.blasfeo_root()
    if args.command == "exec":
        run(args.rest, env=stack.binding_env())
        return
    for name in ("sources", "vcpkg", "colcon") if args.command == "all" else (args.command,):
        stage(name, stack)


if __name__ == "__main__":
    try:
        main(sys.argv[1:])
    except NativeStackError as error:
        sys.exit(f"native_stack: {type(error).__name__}: {error}")

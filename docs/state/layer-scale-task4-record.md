# Layer scale, wave 0, Task 4: BLASFEO from conda-forge — record

Task 4 of `docs/state/layer-scale-plan.md` (tesseract_concurrent_trajopt, branch
`docs/layer-scale`; approved 2026-12-16), run as its own session on the mini on 2026-12-16 from
about 15:55, at the owner's request, beside the wave's own session.

- Binding: branch `build/blasfeo-from-conda` of `jf---/tesseract_nanobind`, from
  `feat/piqp-duals-derivatives` at `3476b2a7` (Task 1's head on the fork, fetched 2026-12-16).
- trajopt: branch `build/piqp-blasfeo-option` of `jf---/trajopt`, from `569b5a18` (the binding's
  pin), one commit: `571934be`.
- Machine: the mini, Apple M5 Pro, 6 performance cores, 64 GiB; arm64 macOS (Darwin 27.2). The
  wave's other session ran at the same time (load average 10 to 19 throughout). Nothing timed is
  recorded here. Heavy work of this session, for the wave's load records: native builds 15:57 to
  16:03 and 16:12 to 16:16, the wheel at 16:16, the full suite (under the
  machine-wide pytest lock).

## Status

Steps 1 to 3 done on arm64 macOS; Step 4 blocked (see "Blocked"). The task is blocked, not
closed: its acceptance asks for four platforms.

## What conda-forge has (read 2026-12-16)

`libblasfeo` 0.1.4.3, build 2 of the feedstock's recipe (`recipe.yaml` in each package's
`info/recipe`). On x86-64 the recipe builds one package per micro-architecture level and numbers
it by level: build 100+n is level 1, `TARGET=X64_INTEL_CORE`, run-dependency
`_x86_64-microarch-level >=1`; build 300+n is level 3, `X64_INTEL_HASWELL`, `>=3`. Checked by
reading `blasfeo_target.h` in each downloaded package, and by disassembling
`blasfeo_processor_library_features`: the CORE builds return SSE3 alone (`0x8`), HASWELL returns
AVX2 and FMA (`0x6`), APPLE_M1 returns 0.

| platform | build (locked) | BLASFEO target | library |
| --- | --- | --- | --- |
| linux-64 | `h5477f3f_102` | X64_INTEL_CORE | `lib/libblasfeo.so.0.1.4.3` |
| linux-64 (not used) | `h867a947_302` | X64_INTEL_HASWELL | same |
| win-64 | `hb6b5667_102` | X64_INTEL_CORE | `Library/bin/blasfeo.dll`, `Library/lib/blasfeo.lib` |
| win-64 (not used) | `h02ad9dd_302` | X64_INTEL_HASWELL | same |
| osx-arm64 | `hadf3516_102` | ARMV8A_APPLE_M1 | `lib/libblasfeo.0.1.4.3.dylib`, minos 11.0 |
| linux-aarch64 | `h39cb2c2_102` | ARMV8A_ARM_CORTEX_A76 | `lib/libblasfeo.so.0.1.4.3` |

Every package ships `share/cmake/blasfeo/blasfeoConfig.cmake` (relocatable, target `blasfeo`) and
exports the `blasfeo_*` API only: no plain `dgemm_` or `dpotrf_` beside OpenBLAS's in one
process. The source is BLASFEO's tag `0.1.4.3` (`5cb0a065`, tarball sha256 `92e33e00…9046`)
with the feedstock's four patches. The licence text is the same in all five packages.

## What ran

| step | what | result |
| --- | --- | --- |
| baseline | today's `native_stack.py` (HEAD `3476b2a7`), `all`, trajopt `569b5a18`; then the bindings, editable | 19 packages, 1 min 44 s (ccache); `0.36.0.1.dev26` installed |
| 1 (red) | `test_sparse_multistage_reaches_the_sparse_ldlt_solution` on the baseline | **1 failed, 24 passed**: "kkt solver sparse_multistage not supported, PIQP has to be built with Blasfeo" |
| 1 (red) | packaging tests of the refusal, the lock, the repair (agent B) | 44 failed, 2 passed (the 2 repair tests pass on the old code: the repair already follows any `--lib-dir`) |
| 1 (red) | the licence test; the Linux loader path; the clean restart; the cache key; the wheel check | 1, 1, 2, 4 failed; the check: collection error (no script) |
| 2 | trajopt option, its CTest `piqp_blasfeo_consumer` (agent A) | red: configure refuses the PIQP without BLASFEO, 0/1; green 1/1 (`sparse_multistage x = -0.6 -0.8`, agrees with `sparse_ldlt`); unset, the cache and `build.ninja` equal HEAD's |
| 3 | `pixi run native-build`, first run | **failed**, and rightly: trajopt's ext found the baseline's PIQP in `ws/install` and refused it (no BLASFEO). Fixed at the root: decision 9 |
| 3 | `pixi run native-build`, rerun | 19 packages, 41.8 s; "Found blasfeo: …/.pixi/envs/blasfeo/lib/libblasfeo.dylib"; "PIQP found: building sco::PIQPModel", "… trajopt_sqp::PIQPSolver"; `libpiqp.dylib` loads `@rpath/libblasfeo.0.dylib` |
| 3 | the wheel, as the macOS leg (pip wheel, `repair_macos_wheel.py` with the env's `lib` as a `--lib-dir`, `check_wheel_blasfeo.py`) | `libblasfeo.0.1.4.3.dylib` bundled; libpiqp loads it from `@loader_path`; check: "arm64: libblasfeo compiled for none (0x0000)" |
| 3 (green) | the two PIQP test files, the licence tests, from the wheel installed in a fresh venv (uv, Python 3.12, no C++ stack, no `DYLD_LIBRARY_PATH`) | **28 passed**: Task 2's 25 (11 + 14, the multistage test among them) and 3 licence tests |
| 3 | `test-packaging` | **110 passed** |
| 3 | full suite from the wheel, `-n auto` under the lock, first run (16:18 to 16:32) | 24 failed, 6132 passed, 1 xfailed, 6 errors. 22 failures: existing tests of the build scripts (`tests/scripts/test_native_stack_{colcon,vcpkg}.py`, `tests/test_wheel_cache.py`) built a `Stack` without the new field, ran `colcon_command` without a prefix, or named no `blasfeo` in the cache key (decision 17). 2 failures and 6 errors: the TWC workcell submodule was not checked out in this worktree (CI fetches it) |
| 3 | the fixes: `blasfeo_prefix` defaults to `None`; the colcon tests' setup gets a BLASFEO prefix; the cache key's fixture names a libblasfeo; `git submodule update --init ws/src/tesseract_ros_workcell` | those 52 tests: 51 passed, then 52 |
| 3 | full suite from the wheel, second run, HEAD `0be8dabf` (16:36 to 16:53, load 13.5 before, 28.7 after) | **6162 passed, 1 xfailed** (the xfail is the suite's own), 17 min 22 s |
| — | `lint` (ruff), `ruff format --check`, `check-changelog`, `docs-build` (zensical `--strict`) | clean; "No issues found" |

Logs are under the worktree's `build/task4/logs/` (gitignored), first line the command.

## The wheel

| | |
| --- | --- |
| file | `tesseract_robotics_nanobind-0.36.0.1.dev31-cp312-abi3-macosx_12_0_arm64.whl` |
| version | `0.36.0.1.dev31` (setuptools-scm, clean tree; not a release) |
| sha256 | `ad14d5ea09c2285bf02de750cb20d0f187bdf6343cf7036992c48aeac7a54ecf` |
| support wheel | `tesseract_robotics_nanobind_support-0.36.0.1.dev31-py3-none-any.whl`, sha256 `d184019e6dc74da4a7c7a2dfdf80ee2c3bf0f3c8267ba5830ca81d82635214d5` |
| where | `~/Code/wheelhouse/task4-blasfeo-from-conda/` (a subdirectory, so nothing that takes the newest wheel of the wheelhouse picks it up instead of Task 2's) |
| binding | `dce777d3` (`build/blasfeo-from-conda`) |
| trajopt | `571934be` (`build/piqp-blasfeo-option`) |
| PIQP | `v0.8.0`, `846fe8fa` (cloned by trajopt's ext), `BUILD_WITH_BLASFEO=ON`, OpenMP off |
| BLASFEO | conda-forge `libblasfeo` 0.1.4.3 `hadf3516_102` (package sha256 `7c71615e…1d28`), from tag `0.1.4.3` (`5cb0a065`), ARMV8A_APPLE_M1 |

It is not Task 2's wheel and replaces nothing: beat-reference stays on Task 2's.

## Decisions

1. **Base.** The branch starts from `feat/piqp-duals-derivatives` (`3476b2a7`), as the session
   brief says, not from `build/piqp-0.8-blasfeo-on-main`. The overlay ports `blasfeo` and `piqp`
   exist only on the latter, so on this branch there is nothing to remove: the acceptance's "the
   two overlay ports are gone" holds by construction, and `scripts/native_stack.toml` does not
   change. When the two branches meet, the overlay ports and their `native_stack.toml` lines are
   dropped. The multistage test is taken from `build/piqp-0.8-blasfeo-on-main` unchanged, so
   Task 2's 25 tests are this branch's 25.
2. **One pixi environment for BLASFEO alone** (`blasfeo`, no default feature, no solve group).
   The prefix's `include/` becomes an include directory of PIQP's consumers through
   `blasfeoConfig.cmake`; a prefix that held anything else would leak its headers into the
   stack's build.
3. **X64_INTEL_CORE on x86-64**, pinned by build string per platform. The wheel then runs on every
   x86-64 CPU, at the cost of `sparse_multistage` speed on AVX2 machines; HASWELL would die with an
   illegal instruction on CPUs without AVX2 and FMA. `check_wheel_blasfeo.py` refuses an x86-64
   wheel whose bundled library reports anything but SSE3. Linux aarch64 gets conda-forge's
   CORTEX_A76 build as it is (ARMv8.2); a Cortex-A72 machine (Raspberry Pi 4) is not covered by
   that target. Recorded, not changed: the plan pins x86-64 only.
4. **The handover to trajopt** is one cache variable, `TRAJOPT_PIQP_BLASFEO_ROOT` (the env's
   prefix, `Library` on Windows). trajopt passes PIQP the include dir and library as cache
   entries, so PIQP's `Findblasfeo` searches no default path, and refuses a PIQP found on the
   search path without BLASFEO. PIQP's installed config `find_dependency(blasfeo)`s, so every
   consumer gets `blasfeo_DIR` too; without it `find_package(piqp QUIET)` in trajopt_sco and
   trajopt_sqp drops PIQP silently (agent A reproduced it). The conda prefix never joins
   `CMAKE_PREFIX_PATH`.
5. **The refusal** is in `native_stack.py`: `colcon`, `all` and `exec` raise
   `MissingBlasfeoPrefixError` before any stage, `InvalidBlasfeoPrefixError` for a prefix without
   the header, library or config. `sources` and `vcpkg` do not need it.
6. **The pixi tasks** get the prefix from `pixi run --locked -e blasfeo 'echo $CONDA_PREFIX'`,
   which holds wherever the envs live (they are detached on the mini); an empty answer is refused.
7. **The licence** ships as package data, `tesseract_robotics/third_party_licenses/blasfeo/LICENSE.txt`,
   in every platform's wheel, with a test (`tests/scripts/test_third_party_licenses.py`). Not as a
   PEP 639 `License-File`: the reference test `test_license_metadata.py` pins those to `LICENSE`
   and `NOTICE`, and editing a reference test is the owner's.
8. **The Linux loader path** gets `<build root>/blasfeo_runtime`, links to libblasfeo alone (the
   CI leg the same in `$RUNNER_TEMP`), not the env's `lib/`, which also holds conda's libgomp 16.2
   and libgcc: on `LD_LIBRARY_PATH` conda's libgomp would shadow the system's the stack is linked
   against, and auditwheel would bundle it (libgomp is not on the manylinux whitelist).
9. **A changed BLASFEO starts the colcon stage clean.** trajopt's ext uses an installed PIQP when
   it finds one, so after a BLASFEO change the old PIQP in `ws/install` would be kept (or, with the
   option, refused, as happened on the first run). When the `blasfeo` entry of the colcon identity
   differs from the recorded one (or the record predates it), the stage removes `ws/build` and
   `ws/install` first; any other input change keeps the incremental build.
10. **The native cache in CI** keys on the env's `libblasfeo` conda record (`wheel_cache.py`,
    `BlasfeoRecordError`), as macOS's libomp record; `.github/actions/native-linux/` became a
    native input. A fixture of `test_wheel_cache.py` gained the new key; no assertion changed.
11. **Windows**: below.
17. **Existing tests changed in their setup only.** The plan requires `colcon_command` and
    `binding_env` to refuse without a prefix, so the colcon tests of `native_stack.py` get a
    stand-in BLASFEO prefix (a helper beside their libomp stand-in), and the cache key tests'
    environment dicts gain the `blasfeo` field the key now reads. No assertion changed; the
    libblasfeo record goes before homebrew's in the artifact name, so the existing "ends with
    homebrew and libomp" assertion holds as written. `Stack.blasfeo_prefix` defaults to `None`
    (the sources and vcpkg stages need none; `blasfeo_root()` refuses it).
12. **Fan-out.** The session brief asks for subagents; the global rules ask for Opus at medium
    effort from a pinned agent definition, and none exists on the mini. The Agent tool takes model
    and effort per dispatch, so the three subagents (trajopt option; native_stack, pixi and repair;
    wheels.yml and the wheel check) were dispatched as Opus at medium effort, each with its own
    files. The record was written here: it waits on every other result.
13. **The baseline stack** reused the vcpkg tree of the wave's binding worktree through an APFS
    clone, read only there; in the clone `vcpkg remove piqp blasfeo` took out the overlay ports'
    packages (no file of either left in `share`, `lib`, `include`).
14. **The trajopt worktree** is `~/Code/trajopt/.claude/worktrees/piqp-blasfeo-option`; `.claude/`
    and `build-task4/` went into that clone's `.git/info/exclude` (not a tracked file), so the
    main checkout's status stays clean.
15. **The trajopt pin** is recorded where `569b5a18` was: `dependencies.rosinstall`,
    `build_identity.UPSTREAM_SOURCES` (comment: not yet an upstream PR), the `upstream/trajopt`
    gitlink, and `.gitmodules`' branch, now `build/piqp-blasfeo-option` (no `nanobind-pin/…`
    branch: creating one is not among the branches this wave may push).
16. **The workflow files are not on the fork** (see "Blocked"). Their change is committed as
    `docs/state/layer-scale-task4-wheels-yml.patch` (it applies with `git apply` on this branch's
    head) and as the local branch `build/blasfeo-from-conda-workflow` on the mini.

## Windows

The plan leaves open how the Windows leg links a clang-built `blasfeo.dll` into an MSVC build.
**Decision: it links conda-forge's DLL as it is, and Windows ships with `sparse_multistage`.**
Nothing in the binding says otherwise, so no refusal message and no page change are needed.

- conda-forge builds `blasfeo.dll` with `clang-cl` (`build.bat`, `-DCMAKE_C_COMPILER=clang-cl`),
  which emits the MSVC ABI. Its imports are `KERNEL32.dll`, `VCRUNTIME140.dll` and the UCRT's
  `api-ms-win-crt-*` (read with `llvm-objdump -p`): the runtime the MSVC build uses, no clang
  runtime. Its interface is C; `blasfeo.lib` is a COFF import library MSVC's linker reads.
- conda-forge's own win-64 `piqp` 0.8.1 is built by MSVC (`compiler('cxx')`, `bld.bat` with
  `-DBUILD_WITH_BLASFEO=ON`) against this `libblasfeo`: the same link, in production.
- The leg gives delvewheel a directory holding `blasfeo.dll` alone, not the env's `bin`, which
  also holds conda's `vcruntime140` and `vcomp140`.

Not shown: a Windows build of this branch.

## Blocked

- **Step 4, the four platforms.** `wheels.yml` cannot be dispatched on the fork: its default
  branch (`main`, `94bf74d2`) has `wheels-linux.yml`, `wheels-macos.yml` and `wheels-windows.yml`
  and no `wheels.yml`, and GitHub dispatches only workflows on the default branch. A push to
  `build/**` does not trigger it either (it runs on `main` and `dev**`). Linux x64, Linux aarch64
  and Windows x64 are not shown; arm64 macOS is shown only by the local build above. They wait
  for the pull request. With them wait: whether `pixi run … printenv` resolves from the Windows
  bash step, delvewheel's name for the bundled DLL, auditwheel's policy with libblasfeo, the audit
  job's second `setup-pixi` (it now also runs `native-linux`'s), and the acceptance's "the x86-64
  wheels bundle the X64_INTEL_CORE build", which `check_wheel_blasfeo.py` checks there.
- **The workflow change cannot reach the fork.** The push of the commit that changed
  `.github/workflows/wheels.yml` and `.github/actions/native-linux/action.yml` was refused:
  "refusing to allow a Personal Access Token to create or update workflow … without `workflow`
  scope". The token is the owner's; changing it is not this session's. The change is on the fork
  as a patch (decision 16).
- **Upstream.** Nothing was opened. The two pull requests are drafted below.

## Draft: pull request to tesseract-robotics/trajopt

From `jf---/trajopt:build/piqp-blasfeo-option` (`571934be`), today on top of the binding's
integration pin `569b5a18`; to be rebased on trajopt's `master` (with #638) before opening.

> **trajopt_ext/piqp: build PIQP with BLASFEO from a given prefix (`TRAJOPT_PIQP_BLASFEO_ROOT`)**
>
> PIQP's `sparse_multistage` KKT solvers need PIQP built with BLASFEO. The PIQP trajopt clones
> when it finds none is built without it, so `kkt_solver = sparse_multistage` fails at setup
> ("PIQP has to be built with Blasfeo").
>
> This adds a cache variable, `TRAJOPT_PIQP_BLASFEO_ROOT`: the prefix of a BLASFEO install
> (`include/blasfeo_target.h`, the library, `share/cmake/blasfeo/blasfeoConfig.cmake`, as
> conda-forge's `libblasfeo` lays it out; on Windows the env's `Library`).
>
> - Unset: nothing changes (the ExternalProject's cache file and `build.ninja` are identical).
> - Set: the three paths are checked; PIQP is built with `BUILD_WITH_BLASFEO=ON`, with
>   `blasfeo_INCLUDE_DIR` and `blasfeo_LIBRARY` given, so its `Findblasfeo` searches no default
>   path, and `blasfeo_DIR` for its config. The prefix is not added to `CMAKE_PREFIX_PATH`.
> - Set, and a PIQP is already found without `PIQP_HAS_BLASFEO`: configure fails instead of using it.
> - Test `piqp_blasfeo_consumer` (with `TRAJOPT_ENABLE_TESTING` and the option): a downstream
>   project finds the installed PIQP and solves a QP with `sparse_ldlt` and `sparse_multistage`,
>   which must agree.
>
> Note for consumers: PIQP's installed config calls `find_dependency(blasfeo)` in config mode,
> so `trajopt_sco` and `trajopt_sqp` (`find_package(piqp QUIET)`) need `blasfeo_DIR` (or the
> BLASFEO prefix on their search path); without it the QUIET find drops PIQP with no message.
> A follow-up could forward `blasfeo_DIR` or make those finds loud when the option is set.
>
> Not covered: no CI leg here passes a BLASFEO root, so the test does not run in trajopt's CI
> yet; the Windows paths follow conda-forge's layout but are untested; the test's DLL path uses
> `ENVIRONMENT_MODIFICATION` (CMake 3.22); `TRAJOPT_PACKAGE`'s cpack dependencies do not list
> blasfeo. Tested on arm64 macOS with conda-forge's `libblasfeo` 0.1.4.3.

## Draft: pull request to tesseract-robotics/tesseract_nanobind

From `jf---/tesseract_nanobind:build/blasfeo-from-conda`, with the workflow patch applied
(`docs/state/layer-scale-task4-wheels-yml.patch`), and after the trajopt pull request, whose
commit the pin must name. Stacked on `feat/piqp-duals-derivatives`.

> **PIQP's `sparse_multistage` in the published wheels: BLASFEO from conda-forge's `libblasfeo`**
>
> `PIQPKKTSolver.sparse_multistage` is bound, but the PIQP trajopt builds has no BLASFEO, so PIQP
> refuses the setting at setup. This builds it with BLASFEO on every platform, without building
> BLASFEO:
>
> - **pixi env `blasfeo`**: `libblasfeo` 0.1.4.3 alone, locked per platform; on linux-64 and win-64
>   the X64_INTEL_CORE build (SSE3; conda-forge build 100+n), not HASWELL (AVX2/FMA), so the
>   wheel runs on every x86-64 CPU. A packaging test checks the lock by build string.
> - **`native_stack.py --blasfeo-prefix`**: hands BLASFEO to trajopt by path
>   (`TRAJOPT_PIQP_BLASFEO_ROOT`, `blasfeo_DIR`), never on `CMAKE_PREFIX_PATH`; `colcon`, `all`
>   and `exec` refuse to run without it. The colcon identity carries the BLASFEO, and a changed
>   one starts the stage clean (trajopt keeps an installed PIQP otherwise). On Linux the loader
>   sees libblasfeo alone, not conda's libgomp beside it.
> - **trajopt** at the commit of tesseract-robotics/trajopt#<n> (the option).
> - **wheels.yml**: every leg resolves the env, passes the prefix and `blasfeo_DIR`, bundles
>   libblasfeo (auditwheel, delvewheel, the macOS repair) and runs `check_wheel_blasfeo.py`,
>   which loads the bundled library and refuses an x86-64 one built with AVX, AVX2 or FMA. The
>   native cache keys on the env's libblasfeo record.
> - **Windows** links conda-forge's clang-cl `blasfeo.dll` (MSVC ABI, C interface, VCRUNTIME and
>   UCRT only), as conda-forge's own MSVC-built `piqp` does.
> - BLASFEO's licence (BSD-2-Clause) ships in the wheel under
>   `tesseract_robotics/third_party_licenses/blasfeo/`.
>
> Tests: `test_sparse_multistage_reaches_the_sparse_ldlt_solution` (red before, green after);
> packaging tests for the refusal, the lock, the repair, the loader path, the clean restart, the
> cache key and the wheel check (110). On arm64 macOS, from the installed wheel: the 25 PIQP
> tests, and the full suite (6162 passed, 1 xfailed). `sparse_multistage_parallel` still needs PIQP with OpenMP.
>
> The CI legs of this PR are the first build on Linux and Windows.

Task 4 ended 2026-12-16, blocked: Steps 1 to 3 done and green on arm64 macOS (wheel `0.36.0.1.dev31`, sha256 `ad14d5ea…4ecf`); Step 4, the four platforms, is not shown, because the fork cannot dispatch `wheels.yml` and this token cannot push workflow files. Both wait for the pull request.

# Layer scale, wave 0, Task 4: BLASFEO from conda-forge — record

Task 4 of `docs/state/layer-scale-plan.md` (tesseract_concurrent_trajopt, branch
`docs/layer-scale`; approved 2026-12-16), run as its own session on the mini on 2026-12-16 at the
owner's request, beside the wave's own session.

- Binding: branch `build/blasfeo-from-conda` of `jf---/tesseract_nanobind`, from
  `feat/piqp-duals-derivatives` at `3476b2a7` (Task 1's head on the fork, fetched 2026-12-16).
- trajopt: branch `build/piqp-blasfeo-option` of `jf---/trajopt`, from `569b5a18` (the binding's
  pin in `dependencies.rosinstall`).
- Machine: the mini, Apple M5 Pro, 6 performance cores, 64 GiB; arm64 macOS (Darwin 27.2). The
  wave's other session ran on it at the same time (load average 13.6 at the start); nothing timed
  is recorded here.

## Status

In progress.

## What conda-forge has (read 2026-12-16)

`libblasfeo` 0.1.4.3, build 2 of the feedstock's recipe (`recipe.yaml` in the package's
`info/recipe`). On x86-64 the recipe builds one package per micro-architecture level and numbers
it by level: build 100+n is level 1, `TARGET=X64_INTEL_CORE`, run-dependency
`_x86_64-microarch-level >=1`; build 300+n is level 3, `X64_INTEL_HASWELL`, `>=3`. Checked by
reading `blasfeo_target.h` in each downloaded package.

| platform | build | BLASFEO target | library |
| --- | --- | --- | --- |
| linux-64 | `h5477f3f_102` | X64_INTEL_CORE | `lib/libblasfeo.so.0.1.4.3` |
| linux-64 (not used) | `h867a947_302` | X64_INTEL_HASWELL | same |
| win-64 | `hb6b5667_102` | X64_INTEL_CORE | `Library/bin/blasfeo.dll`, `Library/lib/blasfeo.lib` |
| win-64 (not used) | `h02ad9dd_302` | X64_INTEL_HASWELL | same |
| osx-arm64 | `hadf3516_102` | ARMV8A_APPLE_M1 | `lib/libblasfeo.0.1.4.3.dylib`, minos 11.0 |
| linux-aarch64 | `h39cb2c2_102` | ARMV8A_ARM_CORTEX_A76 | `lib/libblasfeo.so.0.1.4.3` |

Every package ships `share/cmake/blasfeo/blasfeoConfig.cmake` (relocatable, target `blasfeo`)
and exports the `blasfeo_*` API only: no plain `dgemm_` or `dpotrf_` beside OpenBLAS's in one
process (the BLAS API is off, as the removed overlay port had it).

## Decisions

1. **Base.** The branch starts from `feat/piqp-duals-derivatives` (`3476b2a7`) as the session
   brief says, not from `build/piqp-0.8-blasfeo-on-main`. The two overlay ports `blasfeo` and
   `piqp` live only on the latter, so on this branch there is nothing to remove: the plan's
   "the two overlay ports (removed)" holds by construction, and `scripts/native_stack.toml` does
   not change. The multistage test of Task 2,
   `test_sparse_multistage_reaches_the_sparse_ldlt_solution`, is taken from
   `build/piqp-0.8-blasfeo-on-main` unchanged, so Task 2's 25 tests are the 25 of this branch.
2. **One pixi environment for BLASFEO alone.** The prefix's `include/` becomes an include
   directory of PIQP's consumers through `blasfeoConfig.cmake`; a prefix that held anything else
   (the default env's Python, Eigen-less but full of headers) would leak headers into the stack's
   build. So `libblasfeo` lives in an environment `blasfeo` with no default feature, and the
   prefix is that environment's `CONDA_PREFIX`.
3. **The X64_INTEL_CORE build on x86-64.** Pinned by build string; the wheel then runs on every
   x86-64 CPU (SSE3), at the cost of `sparse_multistage` speed on AVX2 machines. HASWELL would
   crash with an illegal instruction on CPUs without AVX2 and FMA. A wheel check loads the bundled
   library and refuses AVX, AVX2 or FMA in `blasfeo_processor_library_features`.
4. **The handover to trajopt** is one cache variable, `TRAJOPT_PIQP_BLASFEO_ROOT`, the prefix
   (on Windows the env's `Library`). trajopt's PIQP is built with `BUILD_WITH_BLASFEO=ON` against
   it; PIQP's installed config `find_dependency(blasfeo)`s, so every consumer also gets
   `blasfeo_DIR=<root>/share/cmake/blasfeo`. The conda prefix never joins `CMAKE_PREFIX_PATH`.
5. **Fan-out.** The session brief asks for subagents; the global rules ask for Opus at medium
   effort from a pinned agent definition, and none exists on the mini. The Agent tool takes model
   and effort per dispatch, so each subagent was dispatched as Opus at medium effort directly.
6. **The baseline stack** (for Step 3's red run) reuses the vcpkg tree of the wave's binding
   worktree by an APFS clone, read only there; in the clone `vcpkg remove piqp blasfeo` took out
   the two overlay ports' packages, so no PIQP or BLASFEO is in the vcpkg prefix (checked: no file
   matches in `share`, `lib`, `include`).
7. **trajopt worktree.** `~/Code/trajopt/.claude/worktrees/piqp-blasfeo-option`; `.claude/` was
   added to that clone's `.git/info/exclude` (not a tracked file) so the main checkout's status
   stays clean.

## Windows

The plan leaves open how the Windows leg links a clang-built `blasfeo.dll` into an MSVC build.
**Decision: it links conda-forge's DLL as it is, and Windows ships with `sparse_multistage`.**

- conda-forge builds `blasfeo.dll` with `clang-cl` (`build.bat`, `-DCMAKE_C_COMPILER=clang-cl`),
  which emits the MSVC ABI. Its imports are `KERNEL32.dll`, `VCRUNTIME140.dll` and the UCRT's
  `api-ms-win-crt-*` (read with `llvm-objdump -p`): the same runtime the MSVC build uses, no
  clang runtime. Its interface is C. `blasfeo.lib` is a COFF import library MSVC's linker reads.
- conda-forge's own win-64 `piqp` 0.8.1 is built by MSVC (`compiler('cxx')`, `bld.bat` with
  `-DBUILD_WITH_BLASFEO=ON`) against this `libblasfeo`: the same link, in production.
- `delvewheel` bundles `blasfeo.dll` from `<prefix>\Library\bin`.

What is not shown: a Windows build of this branch. See "Blocked".

## Blocked

- **The four platforms (Step 4).** `wheels.yml` cannot be dispatched on the fork: its default
  branch has no `wheels.yml`, and GitHub dispatches only workflows on the default branch. Linux
  x64, Linux aarch64 and Windows x64 are therefore not shown, and arm64 macOS is shown only by the
  local build below. They wait for the pull request.

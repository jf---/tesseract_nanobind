# BLASFEO for PIQP's sparse_multistage KKT solver. vcpkg 2026.10.16 has no blasfeo port.
#
# The commit is the one PIQP v0.8.0 pins in its own CI (ci/download_blasfeo.sh: later commits
# move blasfeo_target.h and break the armv8a build). It is 90 commits past the last tag, 0.1.4.3,
# so the port is versioned by the commit's date.
vcpkg_from_github(
    OUT_SOURCE_PATH SOURCE_PATH
    REPO giaf/blasfeo
    REF 6b182bd8c6b5358a8eadc0604dc7b830d39028b1
    SHA512 e1b0e044a2ec2ba97eecee6997e58ec72f8352e8c9da6791d838150a9c501b7736fdc2d151fc8d2c4a9702cd2ccb2d705b467ee3a979ddc8e0f9df9bb439bdf3
    HEAD_REF master
)

# BLASFEO compiles for one micro-architecture, chosen at configure time, and dispatches nothing
# at run time. ARMV8A_APPLE_M1 is the target PIQP's CI builds for arm64 macOS
# (ci/install_all_deps_macos.sh); every Apple Silicon Mac runs it. The other platforms need a
# decision this port does not make: on x64 the choice between X64_INTEL_CORE (SSE3, runs
# everywhere) and X64_INTEL_HASWELL (AVX2 and FMA, faster, crashes on older CPUs) trades the
# wheel's reach against its speed, and GENERIC would understate sparse_multistage.
if(VCPKG_TARGET_IS_OSX AND VCPKG_TARGET_ARCHITECTURE STREQUAL "arm64")
    set(BLASFEO_TARGET ARMV8A_APPLE_M1)
else()
    message(FATAL_ERROR "blasfeo: no BLASFEO target is chosen for ${TARGET_TRIPLET}; see the comment above")
endif()

vcpkg_cmake_configure(
    SOURCE_PATH "${SOURCE_PATH}"
    OPTIONS
        -DTARGET=${BLASFEO_TARGET}
        # Off: the BLAS API exports blasfeo's own dgemm and dpotrf beside OpenBLAS's in one
        # process. PIQP calls the blasfeo_* API only, and its CI builds with it off.
        -DBLAS_API=OFF
        -DBLASFEO_EXAMPLES=OFF
        -DBLASFEO_TESTING=OFF
        -DBLASFEO_BENCHMARKS=OFF
        # As PIQP's CI (ci/build_install_blasfeo.sh): the target is given, not probed by
        # running test programs on the build machine.
        -DBLASFEO_CROSSCOMPILING=ON
)

vcpkg_cmake_install()

vcpkg_cmake_config_fixup(CONFIG_PATH share/cmake/blasfeo)

file(REMOVE_RECURSE "${CURRENT_PACKAGES_DIR}/debug/include" "${CURRENT_PACKAGES_DIR}/debug/share")

vcpkg_install_copyright(FILE_LIST "${SOURCE_PATH}/LICENSE.txt")

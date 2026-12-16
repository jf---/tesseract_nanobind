# PIQP 0.8.0 with BLASFEO. vcpkg 2026.10.16 has no piqp port, and the copy trajopt clones when it
# finds none (trajopt_ext/piqp) is built without BLASFEO, so its sparse_multistage KKT solver
# fails at setup. trajopt requires 0.8.0 or newer and finds this one through find_package.
vcpkg_from_github(
    OUT_SOURCE_PATH SOURCE_PATH
    REPO PREDICT-EPFL/piqp
    REF "v${VERSION}"
    SHA512 cd833380a1883fec12d569e0c3c78f0254a75826ed62164566a5a84833a6e183bb226946b8f17396c5f8c1c8f32a6846be490c94e994c7d8513d5f3da4162129
    HEAD_REF main
)

vcpkg_cmake_configure(
    SOURCE_PATH "${SOURCE_PATH}"
    OPTIONS
        -DBUILD_WITH_BLASFEO=ON
        # sparse_multistage_parallel only; it would have to share the wheel's one libomp
        -DBUILD_WITH_OPENMP=OFF
        # trajopt links only the C++ library
        -DBUILD_C_INTERFACE=OFF
        -DBUILD_PYTHON_INTERFACE=OFF
        # the tests and examples need Matio and fetch googletest
        -DBUILD_TESTS=OFF
        -DBUILD_EXAMPLES=OFF
        -DBUILD_BENCHMARKS=OFF
)

vcpkg_cmake_install()

vcpkg_cmake_config_fixup(CONFIG_PATH lib/cmake/piqp)

file(REMOVE_RECURSE "${CURRENT_PACKAGES_DIR}/debug/include" "${CURRENT_PACKAGES_DIR}/debug/share")

vcpkg_install_copyright(FILE_LIST "${SOURCE_PATH}/LICENSE")

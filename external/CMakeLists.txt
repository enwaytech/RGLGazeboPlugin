
########################################################################
# RobotecGPULidar
########################################################################

set(RGL_PROJECT_DIR "${CMAKE_CURRENT_BINARY_DIR}/RobotecGPULidar")
set(RGL_LIBRARY_DIR "${RGL_PROJECT_DIR}/lib")
set(RGL_SO_FILENAME "libRobotecGPULidar.so")
set(RGL_SO_PATH "${RGL_LIBRARY_DIR}/${RGL_SO_FILENAME}")
set(RGL_INCLUDE_DIR "${RGL_PROJECT_DIR}/include")

set(RGL_CUSTOM_LIBRARY_PATH "" CACHE FILEPATH
    "Path to the custom RobotecGPULidar library build. An alternative to release downloading.")
set(RGL_CUSTOM_API_HEADER_PATH "" CACHE PATH
    "Path to the include directory with API headers compatible with the custom library build
     provided with `RGL_CUSTOM_LIBRARY_FILEPATH`.
     In most cases it will be path to `include` directory of RobotecGPULidar project")

if((RGL_CUSTOM_LIBRARY_PATH AND NOT RGL_CUSTOM_API_HEADER_PATH) OR
   (NOT RGL_CUSTOM_LIBRARY_PATH AND RGL_CUSTOM_API_HEADER_PATH))
    message(FATAL_ERROR "It is required to set both `RGL_CUSTOM_LIBRARY_PATH` and `RGL_CUSTOM_API_HEADER_PATH`\
                         to finish custom RobotecGPULidar configuration")
endif()

if(RGL_CUSTOM_LIBRARY_PATH AND RGL_CUSTOM_API_HEADER_PATH) # Copy custom RobotecGPULidar from the provided location
    file(MAKE_DIRECTORY ${RGL_LIBRARY_DIR})
    file(COPY ${RGL_CUSTOM_LIBRARY_PATH} DESTINATION ${RGL_LIBRARY_DIR})
    file(COPY ${RGL_CUSTOM_API_HEADER_PATH} DESTINATION ${RGL_PROJECT_DIR})
else() # Build RobotecGPULidar from source (upstream publishes no release binaries)
    # Downloads an archive, checks its hash and extracts its top-level directory to `destination`.
    function(rgl_fetch_source url sha256 destination)
        if(EXISTS "${destination}")
            return()
        endif()
        set(archive "${destination}.tar.gz")
        file(DOWNLOAD "${url}" "${archive}" EXPECTED_HASH SHA256=${sha256} STATUS status)
        list(GET status 0 status_code)
        if(NOT status_code EQUAL 0)
            message(FATAL_ERROR "Failed to download ${url}: ${status}")
        endif()
        set(extract_dir "${destination}.extract")
        file(REMOVE_RECURSE "${extract_dir}")
        file(ARCHIVE_EXTRACT INPUT "${archive}" DESTINATION "${extract_dir}")
        file(GLOB top_level_dir LIST_DIRECTORIES true "${extract_dir}/*")
        file(RENAME "${top_level_dir}" "${destination}")
        file(REMOVE_RECURSE "${extract_dir}" "${archive}")
    endfunction()

    # RobotecGPULidar develop after v0.21.0: same API, CUDA runtime linked dynamically
    set(RGL_COMMIT "e03496bdf93b92d3cb83f66d008c5ff07a2b6e5e")
    set(RGL_SOURCE_DIR "${CMAKE_CURRENT_BINARY_DIR}/RobotecGPULidar-${RGL_COMMIT}")
    set(OPTIX_DIR "${CMAKE_CURRENT_BINARY_DIR}/optix-dev-7.2.0")
    rgl_fetch_source(
        "https://github.com/RobotecAI/RobotecGPULidar/archive/${RGL_COMMIT}.tar.gz"
        5ee52953f641ceafcf194c134d0391c6e364c45c84f015fad75dc287f0b971ff
        "${RGL_SOURCE_DIR}")
    # Dependencies pinned in RobotecGPULidar's install_deps.py
    rgl_fetch_source(
        "https://github.com/gabime/spdlog/archive/refs/tags/v1.9.2.tar.gz"
        6fff9215f5cb81760be4cc16d033526d1080427d236e86d70bb02994f85e3d38
        "${RGL_SOURCE_DIR}/external/spdlog")
    rgl_fetch_source(
        "https://github.com/jbeder/yaml-cpp/archive/refs/tags/yaml-cpp-0.9.0.tar.gz"
        25cb043240f828a8c51beb830569634bc7ac603978e0f69d6b63558dadefd49a
        "${RGL_SOURCE_DIR}/external/yaml-cpp")
    rgl_fetch_source(
        "https://github.com/andrew-hardin/cmake-git-version-tracking/archive/18065b734ee59f7628235b2d16546666fff56a93.tar.gz"
        f2e213ce1a354aa708891ced0e2b3d3f13dfaf5f84b16e852d7517768d123264
        "${RGL_SOURCE_DIR}/external/cmake_git_version_tracking")
    # OptiX 7.2 headers, the version RobotecGPULidar is written for
    rgl_fetch_source(
        "https://github.com/NVIDIA/optix-dev/archive/refs/tags/v7.2.0.tar.gz"
        a82bc7da75f3db81be73826a00b694c858be356258323d454f4e1aa78a5670f8
        "${OPTIX_DIR}")

    find_package(CUDAToolkit REQUIRED)
    if(NOT CUDAToolkit_NVCC_EXECUTABLE)
        message(FATAL_ERROR "nvcc not found. Building RobotecGPULidar needs the CUDA compiler (e.g. apt package cuda-nvcc-12-8).")
    endif()

    include(ExternalProject)
    ExternalProject_Add(RobotecGPULidarBuild
        SOURCE_DIR "${RGL_SOURCE_DIR}"
        BINARY_DIR "${RGL_PROJECT_DIR}"
        CONFIGURE_COMMAND ${CMAKE_COMMAND} -E env "OptiX_INSTALL_DIR=${OPTIX_DIR}"
            ${CMAKE_COMMAND} -S <SOURCE_DIR> -B <BINARY_DIR> -G ${CMAKE_GENERATOR}
            -DCMAKE_BUILD_TYPE=Release
            -DCMAKE_CUDA_COMPILER=${CUDAToolkit_NVCC_EXECUTABLE}
            -DBIN2C=${CUDAToolkit_BIN_DIR}/bin2c
            -DRGL_BUILD_TESTS=OFF
            -DRGL_BUILD_TOOLS=OFF
            -DGIT_FAIL_IF_NONZERO_EXIT=FALSE  # the source archive has no git metadata
        INSTALL_COMMAND ""
        BUILD_BYPRODUCTS "${RGL_SO_PATH}"
    )
    set(RGL_INCLUDE_DIR "${RGL_SOURCE_DIR}/include")
endif()

add_library(RobotecGPULidar SHARED IMPORTED GLOBAL)
set_target_properties(RobotecGPULidar PROPERTIES
    IMPORTED_LOCATION ${RGL_SO_PATH}
    INTERFACE_INCLUDE_DIRECTORIES ${RGL_INCLUDE_DIR}
)
if(TARGET RobotecGPULidarBuild)
    add_dependencies(RobotecGPULidar RobotecGPULidarBuild)
endif()

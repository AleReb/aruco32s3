set(upstream "${CMAKE_CURRENT_LIST_DIR}/upstream")
set(ARUCO_FAMILY tagAruco4x4_50 CACHE STRING "AprilTag 3 ArUco family")
if(NOT ARUCO_FAMILY MATCHES "^tagAruco[A-Za-z0-9_]+$")
    message(FATAL_ERROR "Invalid ARUCO_FAMILY: ${ARUCO_FAMILY}")
endif()
if(NOT EXISTS "${upstream}/aruco/${ARUCO_FAMILY}.c")
    message(FATAL_ERROR "Clone AprilRobotics/apriltag into components/apriltag/upstream as described in README.md.")
endif()

file(GLOB common_sources "${upstream}/common/*.c")
list(FILTER common_sources EXCLUDE REGEX "/(getopt|pjpeg|pjpeg-idct)[.]c$")
idf_component_register(
    SRCS "${upstream}/apriltag.c"
         "${upstream}/apriltag_pose.c"
         "${upstream}/apriltag_quad_thresh.c"
         "${upstream}/aruco/${ARUCO_FAMILY}.c"
         ${common_sources}
    INCLUDE_DIRS "${upstream}"
    PRIV_REQUIRES pthread
)
target_compile_definitions(${COMPONENT_LIB} INTERFACE
    ARUCO_HEADER="aruco/${ARUCO_FAMILY}.h"
    ARUCO_CREATE=${ARUCO_FAMILY}_create
    ARUCO_FAMILY_NAME="${ARUCO_FAMILY}"
)

# Upstream debug formatting assumes int32_t is int. Xtensa newlib uses long.
target_compile_options(${COMPONENT_LIB} PRIVATE -O3 -Wno-error=format -Wno-error=char-subscripts)

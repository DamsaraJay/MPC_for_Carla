cmake_minimum_required(VERSION 3.15)
project(hello_carla CXX)

# Root of the LibCarla client install produced by:
#   Util\BuildTools\BuildLibCarla.bat --client
set(CARLA_DEPS "C:/carla/PythonAPI/carla/dependencies" CACHE PATH "CARLA client install root")

add_executable(hello_carla
carla_sim.cpp
EKF.cpp
mpc.cpp
)

# LibCarla 0.9.16 is built as C++14 with the dynamic CRT (/MD, /MDd).
# Consumers must match both or you get ODR/link failures.
target_compile_features(hello_carla PRIVATE cxx_std_14)
set_property(TARGET hello_carla PROPERTY
  MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL")

# NOT marked SYSTEM on purpose: MSVC turns SYSTEM includes into /external:I,
# which are searched *after* AdditionalIncludeDirectories. If vcpkg's user-wide
# MSBuild integration is active it would then shadow CARLA's Boost 1.84.
target_include_directories(hello_carla PRIVATE
  "${CARLA_DEPS}/include"
  "${CARLA_DEPS}/include/system")

target_link_directories(hello_carla PRIVATE "${CARLA_DEPS}/lib")

# Must match LibCarla's own definitions exactly.
target_compile_definitions(hello_carla PRIVATE
  _WIN32_WINNT=0x0600
  HAVE_SNPRINTF
  BOOST_ERROR_CODE_HEADER_ONLY
  LIBCARLA_IMAGE_WITH_PNG_SUPPORT
  NOMINMAX)

# Boost auto-linking is left enabled (as LibCarla does), so the Boost .libs are
# pulled in by pragma from the link directory above and need no naming here.
target_link_libraries(hello_carla PRIVATE
  $<IF:$<CONFIG:Debug>,carla_client_debug.lib,carla_client.lib>
  rpc.lib
  Recast.lib Detour.lib DetourCrowd.lib DetourTileCache.lib DebugUtils.lib
  libpng.lib zlib.lib
  Shlwapi.lib)

# OpenCV 4.11 (vcpkg, dynamic /MD build) for the live preview window.
# Appended on purpose: CARLA's include directories above stay first in the
# search order, so nothing here can shadow CARLA's Boost 1.84. The include
# path ends in /opencv4, a directory holding only opencv2/ -- vcpkg's own
# Boost sits one level up in include/ and never enters the search path.
set(OPENCV_ROOT "C:/Users/JAYARJ2/vcpkg/installed/x64-windows"
  CACHE PATH "vcpkg install root providing OpenCV")
target_include_directories(hello_carla PRIVATE "${OPENCV_ROOT}/include/opencv4")
target_link_directories(hello_carla PRIVATE "${OPENCV_ROOT}/lib")
# core: cv::Mat.  highgui: imshow/waitKey.  imgproc: colour conversion.
target_link_libraries(hello_carla PRIVATE
  opencv_core4.lib opencv_highgui4.lib opencv_imgproc4.lib)

set(QPOASES_ROOT "C:/cpp_libs/qpOASES" CACHE PATH "qpOASES source/build root")
target_include_directories(hello_carla PRIVATE "${QPOASES_ROOT}/include")
target_link_directories(hello_carla PRIVATE "${QPOASES_ROOT}/build/libs/Release")
target_link_libraries(hello_carla PRIVATE qpOASES.lib)


# Eigen 3.3.7, as downloaded by CARLA's own setup for its Chrono integration.
# Eigen is header-only: there is no library to link and no find_package needed,
# only this one include directory. It holds just Eigen/ and unsupported/, so it
# cannot shadow anything either.
set(EIGEN_INCLUDE_DIR "C:/carla/Build/eigen-install/include"
  CACHE PATH "Header-only Eigen 3.3.7")
target_include_directories(hello_carla PRIVATE "${EIGEN_INCLUDE_DIR}")

# Standalone MPC demo: qpOASES + Eigen only, runs without the simulator.
#   cmake --build build --config Release --target mpc_demo
#add_executable(mpc_demo mpc_demo.cpp)
#target_compile_features(mpc_demo PRIVATE cxx_std_14)
#set_property(TARGET mpc_demo PROPERTY
#  MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL")
#target_include_directories(mpc_demo PRIVATE
#  "${QPOASES_ROOT}/include" "${EIGEN_INCLUDE_DIR}")
#target_link_directories(mpc_demo PRIVATE "${QPOASES_ROOT}/build/libs/Release")
#target_link_libraries(mpc_demo PRIVATE qpOASES.lib)

# PC <-> Jetson link tests, no CARLA needed. Boost.Asio comes from CARLA's own
# Boost and is header-only, so there is nothing to link.
#   cmake --build build --config Release --target udp_ping state_client
#add_executable(udp_ping udp_ping.cpp)
#target_include_directories(udp_ping PRIVATE "${CARLA_DEPS}/include/system")
#target_compile_definitions(udp_ping PRIVATE _WIN32_WINNT=0x0600)

#add_executable(state_client state_client.cpp)
#target_include_directories(state_client PRIVATE "${CARLA_DEPS}/include/system")
#target_compile_definitions(state_client PRIVATE _WIN32_WINNT=0x0600)

@echo off
rem Build through carla_env.bat so vcpkg's user-wide MSBuild integration
rem does not shadow CARLA's Boost 1.84.
call C:\carla\carla_env.bat cmake -G "Visual Studio 17 2022" -A x64 -S C:\carla_projects\hello_carla -B C:\carla_projects\hello_carla\build
if errorlevel 1 exit /b 1
call C:\carla\carla_env.bat cmake --build C:\carla_projects\hello_carla\build --config Release
exit /b %errorlevel%

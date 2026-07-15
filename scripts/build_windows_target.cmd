@echo off
setlocal EnableExtensions EnableDelayedExpansion

if "%~1"=="" goto :usage
if not exist "build\CMakeCache.txt" goto :missing_build

set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%VSWHERE%" goto :missing_vswhere
for /f "usebackq delims=" %%I in (`"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSROOT=%%I"
if not defined VSROOT goto :missing_vsroot

call "%VSROOT%\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b 1

rem Codex's Windows shell may contain separate Path and PATH entries. MSBuild
rem cannot spawn CL.exe from that environment, so collapse them after vcvars.
set "ORCA_CLEAN_PATH=!Path!;!PATH!"
set "Path="
set "PATH="
set "Path=!ORCA_CLEAN_PATH!"
set "ORCA_CLEAN_PATH="

set "CONFIG=%~2"
if "%CONFIG%"=="" set "CONFIG=Release"
set "MSBUILD=%VSROOT%\MSBuild\Current\Bin\MSBuild.exe"

if /I "%~1"=="renderer" (
    call :build "build\src\libvgcode\libvgcode.vcxproj"
    if errorlevel 1 exit /b 1
    call :build "build\tests\libvgcode\extrusion_preview_render.vcxproj"
    exit /b
)
if /I "%~1"=="app" (
    rem GUI sources are packaged in a static library. Project references stay
    rem disabled below to avoid broad rebuilds, so build direct dependencies
    rem explicitly before relinking the matched DLL and launcher. libvgcode is
    rem also needed here: renderer changes live in its headers/static library,
    rem and otherwise an app-only build can silently relink stale SDF code.
    call :build "build\src\libvgcode\libvgcode.vcxproj"
    if errorlevel 1 exit /b 1
    call :build "build\src\slic3r\libslic3r_gui.vcxproj"
    if errorlevel 1 exit /b 1
    call :build "build\src\OrcaSlicer.vcxproj"
    if errorlevel 1 exit /b 1
    call :build "build\src\OrcaSlicer_app_gui.vcxproj"
    exit /b
)

:usage
echo Usage: scripts\build_windows_target.cmd ^<renderer^|app^> [Debug^|Release^|RelWithDebInfo]
exit /b 2

:missing_build
echo Missing build\CMakeCache.txt. Configure this checkout once before using this helper.
exit /b 2

:missing_vswhere
echo Visual Studio locator not found: %VSWHERE%
exit /b 2

:missing_vsroot
echo No Visual Studio C++ build tools installation was found.
exit /b 2

:build
"%MSBUILD%" "%~1" /t:Build /p:Configuration=%CONFIG% /p:Platform=x64 /p:BuildProjectReferences=false /m
exit /b %errorlevel%

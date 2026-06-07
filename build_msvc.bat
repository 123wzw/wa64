@echo off
echo ========================================
echo 3D Wiring Path Tool - MSVC 编译脚本
echo ========================================

REM 尝试查找 Visual Studio 2022/2019
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%VSWHERE%" set "VSWHERE=%ProgramFiles%\Microsoft Visual Studio\Installer\vswhere.exe"

if exist "%VSWHERE%" (
    for /f "usebackq delims=" %%i in (`"%VSWHERE%" -latest -prerelease -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do (
        set "VCVARSALL=%%i\VC\Auxiliary\Build\vcvars64.bat"
    )
)

if defined VCVARSALL (
    echo 找到 Visual Studio，调用 vcvarsall...
    call "%VCVARSALL%" x64
) else (
    echo 警告: 未找到 Visual Studio，请确保已安装 VC++ 工具
    echo 尝试使用已配置的环境...
)

echo.
echo 开始编译...

if not exist build mkdir build
cd build

cl.exe /std:c++17 /EHsc /O2 /W4 /I..\include ..\src\main.cpp /Fe:wiring_path.exe

if %ERRORLEVEL% EQU 0 (
    echo.
    echo ========================================
    echo 编译成功！可执行文件: build\wiring_path.exe
    echo ========================================
) else (
    echo.
    echo 编译失败，请检查错误信息
)

cd ..
pause

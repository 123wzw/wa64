@echo off
echo ========================================
echo 3D Wiring Path Tool - MinGW 编译脚本
echo ========================================

where g++ >nul 2>nul
if %ERRORLEVEL% NEQ 0 (
    echo 错误: 未找到 g++ 编译器
    echo 请安装 MinGW-w64 并添加到 PATH 环境变量
    pause
    exit /b 1
)

echo 编译器信息:
g++ --version

echo.
echo 开始编译...

if not exist build mkdir build

g++ -std=c++17 -O3 -Wall -Wextra -Iinclude src\main.cpp -o build\wiring_path.exe

if %ERRORLEVEL% EQU 0 (
    echo.
    echo ========================================
    echo 编译成功！可执行文件: build\wiring_path.exe
    echo ========================================
) else (
    echo.
    echo 编译失败，请检查错误信息
)

pause

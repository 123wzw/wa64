@echo off
echo ========================================
echo 3D 布线路径工具 - 完整功能测试
echo ========================================

if not exist build\wiring_path.exe (
    echo 错误: 请先编译程序！运行 build_msvc.bat 或 build_mingw.bat
    pause
    exit /b 1
)

echo.
echo [测试 1] 单路径基础测试
echo ------------------------------------------------
build\wiring_path.exe test_cube.obj result_1_single.obj -5.0,1.0,0.0,5.0,1.0,0.0

echo.
echo [测试 2] 两条路径 - 无干涉（垂直分层）
echo ------------------------------------------------
build\wiring_path.exe test_cube.obj result_2_safe.obj -5.0,1.5,0.0,5.0,1.5,0.0 -5.0,0.5,0.0,5.0,0.5,0.0 --report report_safe.txt

echo.
echo [测试 3] 两条路径 - 存在干涉（同一平面）
echo ------------------------------------------------
build\wiring_path.exe test_cube.obj result_3_interfere.obj -5.0,1.0,0.0,5.0,1.0,0.0 -5.0,1.02,0.0,5.0,1.02,0.0 --report report_interfere.txt

echo.
echo [测试 4] 三条路径 - 复杂场景
echo ------------------------------------------------
build\wiring_path.exe test_cube.obj result_4_three.obj ^
    -6.0,2.0,0.0,6.0,2.0,0.0 ^
    -6.0,1.0,1.0,6.0,1.0,1.0 ^
    -6.0,0.0,-1.0,6.0,0.0,-1.0 ^
    --report report_three.txt

echo.
echo [测试 5] 禁用干涉检测
echo ------------------------------------------------
build\wiring_path.exe test_cube.obj result_5_nointerfere.obj -5.0,1.0,0.0,5.0,1.0,0.0 -5.0,1.02,0.0,5.0,1.02,0.0 --no-interfere

echo.
echo [测试 6] 自定义干涉阈值（更严格）
echo ------------------------------------------------
build\wiring_path.exe test_cube.obj result_6_strict.obj -5.0,1.5,0.0,5.0,1.5,0.0 -5.0,1.0,0.0,5.0,1.0,0.0 --interfere-thresh 0.6 --report report_strict.txt

echo.
echo ========================================
echo 测试完成！
echo 生成的文件:
echo   - result_1_single.obj        (单路径)
echo   - result_2_safe.obj          (两条路径, 无干涉)
echo   - result_3_interfere.obj     (两条路径, 有干涉+红球标记)
echo   - result_4_three.obj         (三条路径)
echo   - result_5_nointerfere.obj   (禁用干涉检测)
echo   - result_6_strict.obj        (严格干涉阈值)
echo 报告文件:
echo   - report_safe.txt
echo   - report_interfere.txt
echo   - report_three.txt
echo   - report_strict.txt
echo ========================================
pause

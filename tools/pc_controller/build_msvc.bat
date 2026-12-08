@echo off
REM Alternatif: Visual Studio Build Tools (Developer Command Prompt)
cl /EHsc /O2 /std:c++17 src\main.cpp src\input.cpp /Fe:pc_controller.exe ws2_32.lib winmm.lib

@echo off
rem MSVC: mo "x86 Native Tools Command Prompt" (BAT BUOC 32-bit), roi chay file nay
cl /nologo /LD /O2 /EHsc /MT skyscatter.cpp user32.lib /Fe:skyscatter.dll
rem MinGW-w64 (i686):
rem i686-w64-mingw32-g++ -shared -O2 -static -o skyscatter.dll skyscatter.cpp

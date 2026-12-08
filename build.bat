@echo off
rem MSVC: mo "x86 Native Tools Command Prompt" (BAT BUOC 32-bit), roi chay file nay
rem Can MinHook: git clone --depth 1 --branch v1.3.3 https://github.com/TsudaKageyu/minhook.git minhook
cl /nologo /LD /O2 /EHsc /MT /Iminhook\include skyscatter.cpp minhook\src\buffer.c minhook\src\hook.c minhook\src\trampoline.c minhook\src\hde\hde32.c user32.lib /Fe:skyscatter.dll

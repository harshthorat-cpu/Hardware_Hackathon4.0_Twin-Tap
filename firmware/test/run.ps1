# Runs the PC tests. No board needed.
$env:PATH = "C:\msys64\ucrt64\bin;$env:PATH"
$root = Split-Path $PSScriptRoot
$python = "C:\Espressif\tools\python\v6.1.1\venv\Scripts\python.exe"
$firmware = "commands", "console", "motor", "stop", "machine", "switches", "homing", "probe", "tips", "indicator", "pair_test" |
    ForEach-Object { "$root\main\$_.c" }
$flags = "-std=gnu17", "-Wall", "-Wextra", "-Wno-unused-parameter", "-Werror", "-I$PSScriptRoot\stubs", "-I$root\main"

# 1. The firmware on its own
gcc $flags -include "$PSScriptRoot\stubs\capture.h" "$PSScriptRoot\test_main.c" $firmware -lm -o "$PSScriptRoot\twintap_test.exe"
if ($LASTEXITCODE) { exit 1 }
& "$PSScriptRoot\twintap_test.exe"
if ($LASTEXITCODE) { exit 1 }

# 2. The laptop program together with the firmware, on a pretend machine
gcc $flags "$PSScriptRoot\sim.c" ($firmware | Where-Object { $_ -notlike "*console.c" }) -lm -o "$PSScriptRoot\twintap_sim.exe"
if ($LASTEXITCODE) { exit 1 }
& $python "$PSScriptRoot\test_laptop.py"
exit $LASTEXITCODE

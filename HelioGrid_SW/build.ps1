# HelioGrid PC software - build without make (PowerShell).
#
#   .\build.ps1          console program  -> build\heliogrid.exe
#   .\build.ps1 test     build and run the tests
#   .\build.ps1 gui      program with the raylib window
#
# Same compiler flags as the Makefile. Useful because mingw32-make cannot
# read folders whose path contains Hebrew letters (see README).
param([string]$Target = "app")

$ErrorActionPreference = "Stop"
Set-Location $PSScriptRoot
$env:Path = "C:\msys64\ucrt64\bin;" + $env:Path

$flags = @("-std=c11", "-Wall", "-Wextra", "-Wpedantic", "-O2", "-g", "-Iinclude")
$lib = @("src/serial.c", "src/platform.c", "src/protocol.c", "src/parser.c",
         "src/buffer.c", "src/data_manager.c", "src/logger.c",
         "src/energy_analysis.c", "src/pid_analysis.c", "src/application.c",
         "src/dashboard.c", "src/simulator.c")
$tests = @("tests/test_main.c", "tests/test_buffer.c", "tests/test_protocol_parser.c",
           "tests/test_data.c", "tests/test_analysis.c", "tests/test_app.c",
           "tests/test_transport.c")

New-Item -ItemType Directory -Force build | Out-Null

switch ($Target) {
    "app" {
        & gcc @flags -o build/heliogrid.exe src/main.c @lib -lm
    }
    "test" {
        & gcc @flags -Itests -o build/test_runner.exe @tests @lib -lm
        if ($LASTEXITCODE -eq 0) { & .\build\test_runner.exe }
    }
    "gui" {
        & gcc @flags -DHG_WITH_RAYLIB -o build/heliogrid_gui.exe src/main.c src/dashboard_gui.c @lib -lraylib -lopengl32 -lgdi32 -lwinmm -lm
    }
    default { Write-Host "unknown target '$Target' (use: app, test, gui)" }
}
exit $LASTEXITCODE

# HelioGrid - run every test that is possible WITHOUT hardware.
#
#   powershell -ExecutionPolicy Bypass -File .\Simulator_and_Tests\run_all_tests.ps1
#   (or, inside Simulator_and_Tests:  .\run_all_tests.ps1 )
#
# Options:
#   -SkipFirmwareBuild   skip the Arduino Uno compilation (e.g. no Arduino IDE)
#
# Steps:
#   1. Firmware compile for Arduino Uno (arduino-builder from Arduino IDE 1.8.x)
#      + check that the test-only hardware override cannot be built for the Uno
#   2. Strict static warnings of the firmware with host g++ (report only)
#   3. PC software: build + its unit/integration tests
#   4. Firmware unit tests (real firmware code + mocks)
#   5. FW <-> SW link tests (real Telemetry -> real parser)
#   6. System simulator with the real firmware loop (15 scenarios)
#   7. Software integration: simulator output -> PC pipeline (15 scenarios)
#   8. End-to-end: heliogrid.exe --replay on a simulator file
#   9. PID simulation (CSV results)
# Full output: results\test_log.txt. Exit code 0 only if every step passed.
param([switch]$SkipFirmwareBuild)

$ErrorActionPreference = "Continue"
$Here = $PSScriptRoot
$Root = Split-Path $Here -Parent
$FwDir = Join-Path $Root "HelioGrid"
$SwDir = Join-Path $Root "HelioGrid_SW"
Set-Location $Here

# Tools. gcc needs a writable TMP with an ASCII path.
$Msys = "C:\msys64"
$env:Path = "$Msys\ucrt64\bin;$Msys\usr\bin;" + $env:Path
$Work = Join-Path $env:TEMP "hgtool"
New-Item -ItemType Directory -Force (Join-Path $Work "tmp") | Out-Null
$env:TMP = Join-Path $Work "tmp"
$env:TEMP = $env:TMP

New-Item -ItemType Directory -Force build, build\swobj, results, results\sim, results\pid | Out-Null
$Log = Join-Path $Here "results\test_log.txt"
"HelioGrid no-hardware test run  $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')" | Out-File $Log -Encoding utf8

$Results = New-Object System.Collections.ArrayList

# The log is committed to git, so local folder paths are kept out of it.
function Hide-LocalPath([string]$text) {
    foreach ($dir in $Root, $Work, $env:USERPROFILE) {
        foreach ($d in $dir, ($dir -replace "\\", "/")) {
            $text = $text -replace ([regex]::Escape($d) + "[\\/]?"), ""
        }
    }
    return $text
}

function Write-Log([string]$text) {
    Write-Host $text
    Hide-LocalPath $text | Out-File $Log -Append -Encoding utf8
}

# Runs a native program, logs its output, returns its exit code.
function Invoke-Native([string]$exe, [string[]]$arguments) {
    $out = & $exe @arguments 2>&1 | ForEach-Object { "$_" }
    $code = $LASTEXITCODE
    foreach ($l in $out) { Write-Log $l }
    return $code
}

function Add-Result([string]$step, [string]$status, [string]$detail) {
    [void]$Results.Add([pscustomobject]@{ Step = $step; Status = $status; Detail = $detail })
    Write-Log ">>> $step : $status  $detail"
    Write-Log ""
}

$FwSources = Get-ChildItem (Join-Path $FwDir "*.cpp") | ForEach-Object { $_.FullName }
$SwLib = @("serial", "platform", "protocol", "parser", "buffer", "data_manager", "logger",
           "energy_analysis", "pid_analysis", "application", "dashboard", "simulator")
$CxxFlags = @("-std=gnu++11", "-Wall", "-Wextra", "-O2", "-g", "-Imocks", "-I$FwDir")

# ---------------------------------------------------------------------------
Write-Log "=== 1. Firmware compilation for Arduino Uno ==="
if ($SkipFirmwareBuild) {
    Add-Result "1 FW compile (Uno)" "SKIPPED" "-SkipFirmwareBuild"
} else {
    # Arduino IDE 1.8.x from the Microsoft Store lives in WindowsApps, where
    # its programs cannot be started; a copy outside WindowsApps works.
    $tc = Join-Path $Work "arduino"
    if ($env:HG_ARDUINO_TOOLCHAIN) { $tc = $env:HG_ARDUINO_TOOLCHAIN }
    if (-not (Test-Path (Join-Path $tc "arduino-builder.exe"))) {
        $ideDir = $null
        $pkg = Get-AppxPackage -Name "ArduinoLLC.ArduinoIDE" -ErrorAction SilentlyContinue | Select-Object -First 1
        if ($pkg) { $ideDir = $pkg.InstallLocation }
        if ($ideDir -and (Test-Path (Join-Path $ideDir "arduino-builder.exe"))) {
            Write-Log "copying Arduino IDE toolchain from $ideDir to $tc (one time, ~300 MB)"
            New-Item -ItemType Directory -Force $tc | Out-Null
            Copy-Item (Join-Path $ideDir "arduino-builder.exe") $tc
            foreach ($d in "hardware", "tools-builder", "libraries") {
                Copy-Item -Recurse -Force (Join-Path $ideDir $d) $tc
            }
        } elseif (Test-Path "C:\Program Files (x86)\Arduino\arduino-builder.exe") {
            $tc = "C:\Program Files (x86)\Arduino"
        } elseif (Test-Path "C:\Program Files\Arduino\arduino-builder.exe") {
            $tc = "C:\Program Files\Arduino"
        }
    }
    if (-not (Test-Path (Join-Path $tc "arduino-builder.exe"))) {
        Add-Result "1 FW compile (Uno)" "BLOCKED" "arduino-builder not found (install Arduino IDE 1.8.x)"
    } else {
        # arduino-builder cannot handle the Hebrew project path: copy the sketch.
        $sk = Join-Path $Work "sketch\HelioGrid"
        Remove-Item -Recurse -Force (Join-Path $Work "sketch"), (Join-Path $Work "fwbuild"), (Join-Path $Work "fwbuild_neg") -ErrorAction SilentlyContinue
        New-Item -ItemType Directory -Force $sk, (Join-Path $Work "fwbuild"), (Join-Path $Work "fwbuild_neg") | Out-Null
        Copy-Item (Join-Path $FwDir "*.h"), (Join-Path $FwDir "*.cpp"), (Join-Path $FwDir "*.ino") $sk
        $common = @("-compile", "-hardware", "$tc\hardware", "-tools", "$tc\tools-builder",
                    "-tools", "$tc\hardware\tools\avr", "-built-in-libraries", "$tc\libraries",
                    "-fqbn", "arduino:avr:uno", "-warnings", "all")
        $out = & (Join-Path $tc "arduino-builder.exe") @common -build-path (Join-Path $Work "fwbuild") (Join-Path $sk "HelioGrid.ino") 2>&1 | ForEach-Object { "$_" }
        $code = $LASTEXITCODE
        $out | Where-Object { $_ -match "warning|error|Sketch uses|Global variables" } | ForEach-Object { Write-Log $_ }
        $warn = @($out | Where-Object { $_ -match "warning:" }).Count
        $size = ($out | Where-Object { $_ -match "Sketch uses|Global variables" }) -join " / "
        if ($code -eq 0) { Add-Result "1 FW compile (Uno)" "PASS" "$warn warnings; $size" }
        else { Add-Result "1 FW compile (Uno)" "FAIL" "exit code $code" }

        # Negative test: the test-only override must NOT compile for the Uno.
        $neg = & (Join-Path $tc "arduino-builder.exe") @common -build-path (Join-Path $Work "fwbuild_neg") -prefs "compiler.cpp.extra_flags=-DHG_TEST_ONLY_FORCE_HARDWARE_ACCESS" (Join-Path $sk "HelioGrid.ino") 2>&1 | ForEach-Object { "$_" }
        if ($LASTEXITCODE -ne 0 -and ($neg -match "for PC unit tests only")) {
            Add-Result "1b Test override blocked on Uno" "PASS" "#error stops the build as intended"
        } else {
            Add-Result "1b Test override blocked on Uno" "FAIL" "override compiled for the Uno"
        }
    }
}

# ---------------------------------------------------------------------------
Write-Log "=== 2. Firmware strict warnings (host g++, report only) ==="
$strict = @("-std=gnu++11", "-fsyntax-only", "-Wall", "-Wextra", "-Wpedantic", "-Wshadow",
            "-Wconversion", "-Wsign-conversion", "-Wcast-qual", "-Wold-style-cast", "-Wuseless-cast",
            "-Imocks", "-I$FwDir")
$wout = & g++ @strict @FwSources 2>&1 | ForEach-Object { "$_" }
$wlines = @($wout | Where-Object { $_ -match "HelioGrid[\\/][A-Za-z]+\.(cpp|h):\d+:\d+: warning" })
$wlines | ForEach-Object { Write-Log $_ }
Add-Result "2 FW strict warnings" "INFO" "$($wlines.Count) warnings with -Wconversion/-Wsign-conversion/-Wold-style-cast (see log)"

# ---------------------------------------------------------------------------
Write-Log "=== 3. PC software build + unit/integration tests ==="
Push-Location $SwDir
$swFlags = @("-std=c11", "-Wall", "-Wextra", "-Wpedantic", "-O2", "-g", "-Iinclude")
$lib = $SwLib | ForEach-Object { "src/$_.c" }
$c1 = Invoke-Native "gcc" (@($swFlags) + @("-o", "build/heliogrid.exe", "src/main.c") + $lib + @("-lm"))
$tests = @("tests/test_main.c", "tests/test_buffer.c", "tests/test_protocol_parser.c", "tests/test_data.c",
           "tests/test_analysis.c", "tests/test_app.c", "tests/test_transport.c")
$c2 = Invoke-Native "gcc" (@($swFlags) + @("-Itests", "-o", "build/test_runner.exe") + $tests + $lib + @("-lm"))
$t = 1
if ($c1 -eq 0 -and $c2 -eq 0) { $t = Invoke-Native ".\build\test_runner.exe" @() }
$summary = (Get-Content $Log -Tail 3 | Where-Object { $_ -match "checks" }) -join ""
Pop-Location
if ($c1 -ne 0 -or $c2 -ne 0) { Add-Result "3 SW build + tests" "FAIL" "compilation failed" }
elseif ($t -eq 0) { Add-Result "3 SW build + tests" "PASS" $summary }
else { Add-Result "3 SW build + tests" "FAIL" $summary }

# PC objects for the mixed FW/SW test programs
$objOk = $true
foreach ($m in $SwLib) {
    & gcc -std=c11 -O1 -g "-I$SwDir\include" -c "$SwDir\src\$m.c" -o "build\swobj\$m.o" 2>&1 | Out-Null
    if ($LASTEXITCODE -ne 0) { $objOk = $false }
}
$SwObjs = $SwLib | ForEach-Object { "build\swobj\$_.o" }

# ---------------------------------------------------------------------------
Write-Log "=== 4. Firmware unit tests (real firmware + mocks) ==="
$c = Invoke-Native "g++" (@($CxxFlags) + @("-DHG_TEST_ONLY_FORCE_HARDWARE_ACCESS", "-o", "build\fw_unit_tests.exe",
        "fw_unit_tests\test_fw_units.cpp", "mocks\mock_arduino.cpp", "mocks\hgtest.cpp") + $FwSources)
if ($c -ne 0) { Add-Result "4 FW unit tests" "FAIL" "compilation failed" }
else {
    $r = Invoke-Native ".\build\fw_unit_tests.exe" @()
    $s = (Get-Content $Log -Tail 2) -join ""
    Add-Result "4 FW unit tests" ($(if ($r -eq 0) { "PASS" } else { "FAIL" })) $s
}

# ---------------------------------------------------------------------------
Write-Log "=== 5. FW <-> SW link tests ==="
$c = Invoke-Native "g++" (@($CxxFlags) + @("-I$SwDir\include", "-o", "build\fw_sw_link.exe",
        "fw_sw_link\test_fw_sw_link.cpp", "mocks\mock_arduino.cpp", "mocks\hgtest.cpp",
        (Join-Path $FwDir "Telemetry.cpp")) + $SwObjs)
if ($c -ne 0 -or -not $objOk) { Add-Result "5 FW-SW link tests" "FAIL" "compilation failed" }
else {
    $r = Invoke-Native ".\build\fw_sw_link.exe" @()
    $s = (Get-Content $Log -Tail 2) -join ""
    Add-Result "5 FW-SW link tests" ($(if ($r -eq 0) { "PASS" } else { "FAIL" })) $s
}

# ---------------------------------------------------------------------------
Write-Log "=== 6. System simulator (real firmware loop + plant model) ==="
$c = Invoke-Native "g++" (@($CxxFlags) + @("-o", "build\fw_sim.exe", "fw_sim\fw_sim.cpp", "mocks\mock_arduino.cpp") + $FwSources)
$scenarios = @()
if ($c -ne 0) { Add-Result "6 System simulator" "FAIL" "compilation failed" }
else {
    $r = Invoke-Native ".\build\fw_sim.exe" @("--out", "results/sim")
    $s = (Get-Content $Log -Tail 1) -join ""
    Add-Result "6 System simulator" ($(if ($r -eq 0) { "PASS" } else { "FAIL" })) $s
    $scenarios = & .\build\fw_sim.exe --list | ForEach-Object { ($_ -split "\s+")[0] }
}

# ---------------------------------------------------------------------------
Write-Log "=== 7. Software integration: simulator telemetry -> PC pipeline ==="
$c = Invoke-Native "gcc" (@("-std=c11", "-Wall", "-Wextra", "-O1", "-g", "-I$SwDir\include", "-o",
        "build\check_replay.exe", "sw_integration\check_replay.c") + $SwObjs + @("-lm"))
if ($c -ne 0 -or $scenarios.Count -eq 0) { Add-Result "7 SW integration" "FAIL" "compilation failed or no scenarios" }
else {
    $r = Invoke-Native ".\build\check_replay.exe" (@("results/sim") + $scenarios)
    $s = (Get-Content $Log -Tail 1) -join ""
    Add-Result "7 SW integration" ($(if ($r -eq 0) { "PASS" } else { "FAIL" })) $s
}

# ---------------------------------------------------------------------------
Write-Log "=== 8. End-to-end: heliogrid.exe --replay ==="
$e2eCsv = Join-Path $Here "results\sim\e2e_cli.csv"
Remove-Item $e2eCsv, ($e2eCsv -replace "\.csv$", "_summary.csv") -ErrorAction SilentlyContinue
$r = Invoke-Native (Join-Path $SwDir "build\heliogrid.exe") @("--replay", "results/sim/bad_telemetry_telemetry.txt",
        "--fast", "--quiet", "--csv", "results/sim/e2e_cli.csv")
$ok = ($r -eq 0) -and (Test-Path $e2eCsv) -and (Test-Path ($e2eCsv -replace "\.csv$", "_summary.csv"))
$rows = if (Test-Path $e2eCsv) { (Get-Content $e2eCsv | Where-Object { $_ -match "^\d" }).Count } else { 0 }
Add-Result "8 E2E CLI replay" ($(if ($ok) { "PASS" } else { "FAIL" })) "exit $r, CSV data rows $rows, summary file written: $ok"

# ---------------------------------------------------------------------------
Write-Log "=== 9. PID simulation ==="
$c = Invoke-Native "g++" (@($CxxFlags) + @("-o", "build\pid_sim.exe", "pid_sim\pid_sim.cpp", "mocks\mock_arduino.cpp") +
        @("DualAxisTracker", "LightSensors", "PIDController", "Scheduler", "ServoMotor" | ForEach-Object { Join-Path $FwDir "$_.cpp" }))
if ($c -ne 0) { Add-Result "9 PID simulation" "FAIL" "compilation failed" }
else {
    $r = Invoke-Native ".\build\pid_sim.exe" @("results/pid")
    Add-Result "9 PID simulation" ($(if ($r -eq 0) { "PASS" } else { "FAIL" })) "results\pid\pid_summary.csv (SIMULATION ONLY)"
}

# ---------------------------------------------------------------------------
Write-Log "================ SUMMARY ================"
$Results | Format-Table -AutoSize | Out-String -Width 200 | ForEach-Object { Write-Log $_ }
$failed = @($Results | Where-Object { $_.Status -eq "FAIL" }).Count
$blocked = @($Results | Where-Object { $_.Status -eq "BLOCKED" }).Count
Write-Log "Steps failed: $failed, blocked: $blocked. Hardware tests: NOT RUN (no hardware connected)."
Write-Log "Full log: $Log"
exit $(if ($failed -eq 0) { 0 } else { 1 })

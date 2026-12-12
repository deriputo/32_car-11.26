param(
    [string]$OutputDir = 'E:/Codex/32_car 11.26/work/v2.5.2',
    [switch]$TraceLap
)
$ErrorActionPreference = 'Stop'
Push-Location (Join-Path $PSScriptRoot '../..')
try {
    $dir = (New-Item -ItemType Directory -Force $OutputDir).FullName
    $sources = @(
        'tests/full_lap/full_lap.c', 'App/mission_app.c', 'App/curve_app.c',
        'App/corner_app.c', 'App/island_app.c', 'App/recovery_app.c', 'App/task_code_app.c',
        'App/bt_app.c', 'App/sys_app.c', 'App/pid_app.c', 'App/motion_app.c',
        'App/led_app.c', 'Component/pid/pid.c'
    )
    $flags = @('-std=c11', '-Wall', '-Wextra', '-Werror', '-Itests/full_lap',
        '-IApp', '-IComponent/pid', '-IComponent/encoder', '-include',
        'tests/full_lap/fixture_app.h', '-Wl,--wrap=MISSION_UpdateAuto1')
    if ($TraceLap) { $flags += '-DTRACE_LAP' }
    foreach ($pol in 'SET','RESET') {
        $exe = Join-Path $dir "lap252-$pol.exe"
        $log = Join-Path $dir "lap252-$pol.log"
        & gcc @flags "-DTURN_LED_ACTIVE_LEVEL=GPIO_PIN_$pol" @sources -lm -o $exe
        if ($LASTEXITCODE) { throw "Host build failed for $pol" }
        & $exe | Set-Content -Encoding ascii -LiteralPath $log
        if ($LASTEXITCODE) { throw "Host tests failed for $pol" }
        Get-Content -LiteralPath $log -Tail 2
    }
} finally {
    Pop-Location
}

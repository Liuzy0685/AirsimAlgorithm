[CmdletBinding()]
param(
    [switch]$Fly,
    [switch]$SpeedEnvelope,
    [switch]$PreferCheckedMotion,
    [switch]$GeometricTracking,
    [string]$Project = (Join-Path $PSScriptRoot '..\..\Map\CityAirSimSandbox\Blocks.uproject'),
    [string]$EditorExe = 'D:\30817\UE_4.27\Engine\Binaries\Win64\UE4Editor.exe',
    [string]$PythonExe = (Join-Path $env:LOCALAPPDATA 'Python\pythoncore-3.14-64\python.exe'),
    [string]$Dependencies = (Join-Path $PSScriptRoot '..\..\AirsimAlgorithm-feature-wang\tmp\c_frontend_integration\runs\c_integration\venv\Lib\site-packages')
)
$ErrorActionPreference = 'Stop'
if (([int]$SpeedEnvelope.IsPresent+[int]$PreferCheckedMotion.IsPresent+[int]$GeometricTracking.IsPresent) -gt 1) { throw 'Evaluate city motion experiments separately.' }
$repo = Split-Path $PSScriptRoot -Parent
if (-not $env:UAV_MAPPING_SPOOL) {
    try {
        $display = Invoke-RestMethod 'http://127.0.0.1:8000/scene/status' -TimeoutSec 1
        if ($display.mode -eq 'city_readonly' -and $display.ready -eq $true) {
            $env:UAV_MAPPING_SPOOL = Join-Path $repo 'runs\city_display\live'
        }
    } catch { }
}
if ($env:UAV_MAPPING_SPOOL) { $env:UAV_MAPPING_VEHICLE = 'Drone1' }
$Project = (Resolve-Path -LiteralPath $Project).Path
$profile = Join-Path $repo 'configs\city\modular_low_poly_city\mission.json'
$settings = Join-Path $repo 'configs\city\modular_low_poly_city\settings_1.json'
$flight = Join-Path $repo 'configs\city\modular_low_poly_city\flight_1.yaml'
foreach ($required in @($PythonExe,$settings,$profile,$flight)) {
    if (-not (Test-Path -LiteralPath $required)) { throw "Missing required file: $required" }
}
$env:PYTHONDONTWRITEBYTECODE = '1'
$env:PYTHONIOENCODING = 'utf-8'
if (Test-Path -LiteralPath $Dependencies) { $env:PYTHONPATH = "$Dependencies;$env:PYTHONPATH" }
if (-not $env:AIRSIM_PYTHONCLIENT_PATH) {
    $env:AIRSIM_PYTHONCLIENT_PATH = Join-Path $repo '..\airsim\AirSim-main\PythonClient'
}
function Test-AirSimPort {
    $socket = [Net.Sockets.TcpClient]::new()
    try {
        $pending = $socket.ConnectAsync('127.0.0.1',41451)
        return ($pending.Wait(500) -and $socket.Connected)
    } catch { return $false } finally { $socket.Dispose() }
}
if (-not (Test-AirSimPort)) {
    if (-not (Test-Path -LiteralPath $EditorExe)) { throw "Missing Unreal executable: $EditorExe" }
    # Visible simulation is intentional: the operator must be able to observe flight.
    $ueArgs = @("`"$Project`"",'/Game/CityMaps/ModularLowPolyCity','-game','-windowed','-ResX=1280','-ResY=720',"-settings=`"$settings`"")
    $game = Start-Process -FilePath $EditorExe -ArgumentList $ueArgs -PassThru
    $deadline = [DateTime]::UtcNow.AddSeconds(120)
    while (-not (Test-AirSimPort)) {
        if ($game.HasExited) { throw 'City simulator exited before RPC became ready.' }
        if ([DateTime]::UtcNow -gt $deadline) { throw 'Timed out waiting for city RPC. No flight was requested.' }
        Start-Sleep -Milliseconds 500
    }
}
# An existing server is never reset or reconfigured; Python checks its fleet, settings,
# markers, saved map hash, runtime floor geometry and stable landed contact.
$run = Join-Path $repo ('runs\city_trajectory_' + (Get-Date -Format 'yyyyMMdd_HHmmss'))
New-Item -ItemType Directory -Path $run -Force | Out-Null
$cmdArgs = @((Join-Path $repo 'scripts\run_scene_trajectory.py'),
    '--settings-json',$settings,'--mission-profile',$profile,'--blocks-project',$Project,
    '--flight-config',$flight,'--log-file',(Join-Path $run 'flight.log'),
    '--result-json',(Join-Path $run 'result.json'),'--stop-file',(Join-Path $run 'STOP'))
if ($SpeedEnvelope) { $cmdArgs += '--speed-envelope' }
if ($PreferCheckedMotion) { $cmdArgs += '--prefer-checked-motion' }
if ($GeometricTracking) { $cmdArgs += '--geometric-tracking' }
if ($Fly) { $cmdArgs += @('--fly','--confirm-simulation-clearance') }
Write-Host "Logs: $run"
if ($Fly) { Write-Host "Current trajectory obstacle avoidance: PlayerStart -> MissionEnd. Stop request: create $run\STOP" }
else { Write-Host 'Read-only preflight. Add -Fly to execute the current obstacle avoidance mission.' }
$pauseFile = if ($env:UAV_MAPPING_SPOOL) { Join-Path $env:UAV_MAPPING_SPOOL 'flight.active' } else { $null }
$pauseOwner = $null
if ($Fly -and $pauseFile -and -not (Test-Path -LiteralPath $pauseFile)) {
    New-Item -ItemType Directory -Path $env:UAV_MAPPING_SPOOL -Force | Out-Null
    $pauseOwner = [Guid]::NewGuid().ToString()
    @{owner=$pauseOwner;run=$run;purpose='pause extra ground LiDAR before flight'} | ConvertTo-Json | Set-Content -LiteralPath $pauseFile -Encoding utf8
}
Push-Location $repo
try {
    & $PythonExe @cmdArgs
    $runExit = $LASTEXITCODE
} finally {
    Pop-Location
    $resultFile = Join-Path $run 'result.json'
    if ($pauseOwner -and (Test-Path -LiteralPath $resultFile) -and (Test-Path -LiteralPath $pauseFile)) {
        $result = Get-Content -LiteralPath $resultFile -Raw | ConvertFrom-Json
        $owner = Get-Content -LiteralPath $pauseFile -Raw | ConvertFrom-Json
        if ($result.cleanup_verified -eq $true -and $owner.owner -eq $pauseOwner) {
            Remove-Item -LiteralPath $pauseFile
        }
    }
}
exit $runExit

[CmdletBinding()]
param(
    [string]$Project = (Join-Path $PSScriptRoot '..\..\Map\CityAirSimSandbox\Blocks.uproject'),
    [string]$EditorExe = 'D:\30817\UE_4.27\Engine\Binaries\Win64\UE4Editor.exe',
    [string]$PythonExe = (Join-Path $env:LOCALAPPDATA 'Python\pythoncore-3.14-64\python.exe'),
    [string]$Dependencies = (Join-Path $PSScriptRoot '..\..\AirsimAlgorithm-feature-wang\tmp\c_frontend_integration\runs\c_integration\venv\Lib\site-packages')
)
$ErrorActionPreference='Stop'
$repo=Split-Path $PSScriptRoot -Parent
if(-not $env:UAV_MAPPING_SPOOL){$env:UAV_MAPPING_SPOOL=Join-Path $repo 'runs\city_display\live'}
$env:PYTHONDONTWRITEBYTECODE='1';$env:PYTHONIOENCODING='utf-8'
if(Test-Path -LiteralPath $Dependencies){$env:PYTHONPATH=$Dependencies+';'+$env:PYTHONPATH}
$env:AIRSIM_PYTHONCLIENT_PATH=Join-Path $repo '..\airsim\AirSim-main\PythonClient'
& (Join-Path $PSScriptRoot 'run_modular_city.ps1') -Project $Project -EditorExe $EditorExe -PythonExe $PythonExe -Dependencies $Dependencies
if($LASTEXITCODE -ne 0){throw 'City read-only preflight failed; display not started'}
& (Join-Path $PSScriptRoot 'start_city_operator.ps1') -Project $Project -PythonExe $PythonExe
try {
    $existing=Invoke-RestMethod 'http://127.0.0.1:8000/scene/status' -TimeoutSec 2
    if($existing.mode -eq 'city_readonly' -and $existing.ready -eq $true){
        Write-Host 'City display is already running: http://127.0.0.1:8000/';exit 0
    }
} catch { }
Write-Host 'Open http://127.0.0.1:8000/ manually. This command does not take off.'
Write-Host 'Task API is ready on 8790. Copy runs\city_operator\operator.token into the webpage, connect, preflight, create, then explicitly start.'
Push-Location $repo
try { & $PythonExe -m telemetry.scene_server --blocks-project ((Resolve-Path -LiteralPath $Project).Path) --spool $env:UAV_MAPPING_SPOOL }
finally { Pop-Location }

[CmdletBinding()]
param(
    [string]$Project = (Join-Path $PSScriptRoot '..\..\Map\CityAirSimSandbox\Blocks.uproject'),
    [string]$PythonExe = (Join-Path $env:LOCALAPPDATA 'Python\pythoncore-3.14-64\python.exe')
)
$ErrorActionPreference='Stop'
$repo=Split-Path $PSScriptRoot -Parent
$env:PYTHONDONTWRITEBYTECODE='1'; $env:PYTHONIOENCODING='utf-8'
$dependencies=Join-Path $repo '..\AirsimAlgorithm-feature-wang\tmp\c_frontend_integration\runs\c_integration\venv\Lib\site-packages'
if (Test-Path -LiteralPath $dependencies) { $env:PYTHONPATH=$dependencies+';'+$env:PYTHONPATH }
if (-not $env:AIRSIM_PYTHONCLIENT_PATH) { $env:AIRSIM_PYTHONCLIENT_PATH=Join-Path $repo '..\airsim\AirSim-main\PythonClient' }
$runtime=Join-Path $repo 'runs\city_operator'
$credential=Join-Path $runtime 'operator.token'
$endpoint='http://127.0.0.1:8790/api/v1'
$projectPath=(Resolve-Path -LiteralPath $Project).Path
function Test-CityAPI {
    if (-not (Test-Path -LiteralPath $credential)) { return $false }
    try {
        $headers=@{Authorization=('Bearer '+(Get-Content -LiteralPath $credential -Raw).Trim())}
        $caps=Invoke-RestMethod ($endpoint+'/capabilities') -Headers $headers -TimeoutSec 2
        $service=Get-Content -LiteralPath (Join-Path $runtime 'service.json') -Raw | ConvertFrom-Json
        if ($caps.mission_mode -ne 'city_single' -or -not $caps.flight_enabled -or $service.project -ne $projectPath) {
            throw 'Port 8790 is serving another profile; stop that service cooperatively before switching.'
        }
        return $true
    } catch { return $false }
}
if (Test-CityAPI) { Write-Host "City task API already ready: $endpoint"; return }
if (Get-NetTCPConnection -LocalPort 8790 -State Listen -ErrorAction SilentlyContinue) {
    throw 'Port 8790 is occupied and could not authenticate the selected city API. No second service was started.'
}
New-Item -ItemType Directory -Path $runtime -Force | Out-Null
if (-not $env:UAV_MAPPING_SPOOL) { $env:UAV_MAPPING_SPOOL=Join-Path $repo 'runs\city_display\live' }
$stamp=Get-Date -Format 'yyyyMMdd_HHmmss'
$stopFile=Join-Path $runtime ("service_"+$stamp+'.STOP')
$out=Join-Path $runtime ("service_"+$stamp+'.out.log')
$err=Join-Path $runtime ("service_"+$stamp+'.err.log')
$argsList=@('-B',('"'+(Join-Path $repo 'scripts\city_operator_api.py')+'"'),'--blocks-project',('"'+$projectPath+'"'),
    '--runtime-dir',('"'+$runtime+'"'),'--spool',('"'+$env:UAV_MAPPING_SPOOL+'"'),'--allow-flight','--stop-file',('"'+$stopFile+'"'))
$process=Start-Process -FilePath $PythonExe -ArgumentList $argsList -WorkingDirectory $repo -WindowStyle Hidden -PassThru -RedirectStandardOutput $out -RedirectStandardError $err
@{pid=$process.Id;project=$projectPath;stop_file=$stopFile;stdout=$out;stderr=$err} | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $runtime 'process.json') -Encoding utf8
$deadline=(Get-Date).AddSeconds(45)
while ((Get-Date) -lt $deadline) {
    if ($process.HasExited) { throw "City API exited; inspect $err" }
    if (Test-CityAPI) { Write-Host "City task API ready: $endpoint"; Write-Host "Credential file: $credential"; return }
    Start-Sleep -Milliseconds 500
}
throw "City API did not become ready; inspect $err (process left intact)."

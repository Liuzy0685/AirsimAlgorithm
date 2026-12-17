[CmdletBinding()]
param(
    [string]$Project=(Join-Path $PSScriptRoot '..\..\Map\CityAirSimSandbox\Blocks.uproject'),
    [string]$EditorExe='D:\30817\UE_4.27\Engine\Binaries\Win64\UE4Editor.exe',
    [string]$PythonExe=(Join-Path $env:LOCALAPPDATA 'Python\pythoncore-3.14-64\python.exe'),
    [int]$Port=8790,
    [string]$AirSimPythonClientPath=$env:AIRSIM_PYTHONCLIENT_PATH
)
$ErrorActionPreference='Stop'
$repo=Split-Path $PSScriptRoot -Parent
$runtime=Join-Path $repo 'runs\operator_open_5'
if(Get-NetTCPConnection -LocalPort $Port -State Listen -ErrorAction SilentlyContinue){throw "Port $Port is occupied. Existing services were left untouched."}
$env:PYTHONDONTWRITEBYTECODE='1';$env:PYTHONIOENCODING='utf-8'
$deps=Join-Path $repo '..\AirsimAlgorithm-feature-wang\tmp\c_frontend_integration\runs\c_integration\venv\Lib\site-packages'
if(Test-Path -LiteralPath $deps){$env:PYTHONPATH=$deps+';'+$env:PYTHONPATH}
if ($AirSimPythonClientPath) {
    if (-not (Test-Path -LiteralPath (Join-Path $AirSimPythonClientPath 'airsim\__init__.py'))) {
        throw 'AirSimPythonClientPath must contain airsim\__init__.py. Existing environment was not changed.'
    }
    $env:AIRSIM_PYTHONCLIENT_PATH=(Resolve-Path -LiteralPath $AirSimPythonClientPath).Path
} else {
    $bundledAirSimClient=Join-Path $repo '..\airsim\AirSim-main\PythonClient'
    if (Test-Path -LiteralPath (Join-Path $bundledAirSimClient 'airsim\__init__.py')) {
        $env:AIRSIM_PYTHONCLIENT_PATH=(Resolve-Path -LiteralPath $bundledAirSimClient).Path
    }
    # Otherwise retain normal import resolution, including a configured virtualenv .pth file.
}
New-Item -ItemType Directory -Path $runtime -Force | Out-Null
$stamp=Get-Date -Format yyyyMMdd_HHmmss
$stop=Join-Path $runtime ("service_"+$stamp+'.STOP')
$out=Join-Path $runtime ("service_"+$stamp+'.out.log')
$err=Join-Path $runtime ("service_"+$stamp+'.err.log')
$argsList=@('-B',('"'+(Join-Path $repo 'scripts\editable_spawn_operator.py')+'"'),'--blocks-project',('"'+(Resolve-Path -LiteralPath $Project).Path+'"'),
    '--editor-exe',('"'+$EditorExe+'"'),'--runtime-dir',('"'+$runtime+'"'),'--port',[string]$Port,'--allow-flight','--stop-file',('"'+$stop+'"'))
$p=Start-Process -FilePath $PythonExe -ArgumentList $argsList -WorkingDirectory $repo -WindowStyle Hidden -PassThru -RedirectStandardOutput $out -RedirectStandardError $err
@{pid=$p.Id;stop_file=$stop;stdout=$out;stderr=$err;port=$Port} | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $runtime 'process.json') -Encoding utf8
Write-Host "Editable five-aircraft API starting on port $Port. No simulator or flight is started until Apply/Start is explicitly requested."
Write-Host "Credential: $runtime\operator.token ; logs: $out / $err"

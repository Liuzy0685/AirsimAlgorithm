$ErrorActionPreference='Stop'
$repo='D:\30817\Adrone\AirsimAlgorithm-git'
$stage='D:\30817\Adrone\AirsimAlgorithm-feature-wang\tmp\geometric_tracking'
Set-Location -LiteralPath $repo
if(git status --porcelain){throw 'Clean committed source required'}
if(@(Get-CimInstance Win32_Process | Where-Object Name -eq 'UE4Editor.exe').Count){throw 'Existing Unreal instance found'}
$stamp=Get-Date -Format 'yyyyMMdd_HHmmss';$name='five_exchange_'+$stamp
$task=Join-Path $repo ('runs\'+$name+'_task');$run=Join-Path $repo ('runs\'+$name+'_live')
$py='C:\Users\Liuziyi\AppData\Local\Python\pythoncore-3.14-64\python.exe'
$env:PYTHONDONTWRITEBYTECODE='1'
$env:PYTHONPATH='D:\30817\Adrone\AirsimAlgorithm-feature-wang\tmp\c_frontend_integration\runs\c_integration\venv\Lib\site-packages'
$env:AIRSIM_PYTHONCLIENT_PATH='D:\30817\Adrone\airsim\AirSim-main\PythonClient'
$env:PYTHONIOENCODING='utf-8';$env:UAV_PERCEPTION_REUSE='0';$env:UAV_MAPPING_SPOOL=''
& $py (Join-Path $stage 'prepare_five_exchange.py') $task
if($LASTEXITCODE -ne 0){throw 'Offline endpoint check failed; no simulator launched'}
$body=Get-Content (Join-Path $task 'task.json') -Raw | ConvertFrom-Json
$body | Add-Member -NotePropertyName source_commit -NotePropertyValue (git rev-parse HEAD)
$body | ConvertTo-Json -Depth 12 | Set-Content (Join-Path $task 'task.json') -Encoding utf8
$log=Join-Path $task 'Blocks_owned.log'
$game=Start-Process -FilePath 'D:\30817\UE_4.27\Engine\Binaries\Win64\UE4Editor.exe' -ArgumentList @('"D:\30817\Adrone\blocks\Blocks.uproject"','/Game/FlyingCPP/Maps/FlyingExampleMap','-game','-windowed','-ResX=1280','-ResY=720','-settings="D:\30817\Adrone\AirsimAlgorithm-git\configs\acceptance\settings_5.json"',('-abslog="'+$log+'"')) -WindowStyle Hidden -PassThru
@{pid=$game.Id;project='D:\30817\Adrone\blocks\Blocks.uproject';engine_log=$log} | ConvertTo-Json | Set-Content (Join-Path $task 'owned_instance.json')
Write-Output ('TASK='+$task);Write-Output ('RUN='+$run)
& $py (Join-Path $stage 'five_runtime_preflight.py') $task
if($LASTEXITCODE -ne 0){throw 'Runtime preflight failed; no control submitted; simulator left open for verification'}
& $py (Join-Path $repo 'scripts\run_swarm_acceptance.py') --settings-json configs/acceptance/settings_5.json --swarm-config (Join-Path $task 'swarm.yaml') --formation-config configs/acceptance/formation_5.yaml --map-manifest configs/operator/flying_example.json --map-label FlyingCPP/Maps/FlyingExampleMap --blocks-project 'D:\30817\Adrone\blocks\Blocks.uproject' --engine-log $log --test-fixture-json (Join-Path $task 'task.json') --output $run --duration 240 --confirm-simulation-clearance *> (Join-Path $task 'flight_console.txt')
$flightExit=$LASTEXITCODE
if(Test-Path (Join-Path $run 'summary.json')) {Get-Content (Join-Path $run 'summary.json') -Raw | ConvertFrom-Json | Select-Object flight_acceptance_passed,elapsed_s,minimum_sampled_separation_m | ConvertTo-Json -Compress | Write-Output}
Write-Output 'Owned simulator remains open pending independent cleanup verification.'
exit $flightExit

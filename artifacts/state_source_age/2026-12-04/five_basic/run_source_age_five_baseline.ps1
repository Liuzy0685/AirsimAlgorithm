$ErrorActionPreference='Stop'
$repo='D:\30817\Adrone\AirsimAlgorithm-git'
$stage='D:\30817\Adrone\AirsimAlgorithm-feature-wang\tmp\geometric_tracking'
$project='D:\30817\Adrone\blocks\Blocks.uproject'
Set-Location -LiteralPath $repo
if(git status --porcelain){throw 'Clean committed source required'}
if(@(Get-CimInstance Win32_Process | Where-Object Name -eq 'UE4Editor.exe').Count){throw 'Existing Unreal instance found'}
$stamp=Get-Date -Format 'yyyyMMdd_HHmmss';$name='source_age_five_basic_'+$stamp
$task=Join-Path $repo ('runs\'+$name+'_task');$run=Join-Path $repo ('runs\'+$name+'_live')
New-Item -ItemType Directory -Path $task | Out-Null
foreach($file in @('task.json','swarm.yaml','canonical_endpoint_report.json','endpoint_report.json')){Copy-Item -LiteralPath (Join-Path $repo ('runs\five_basic_task_20261203\'+$file)) -Destination (Join-Path $task $file)}
$body=Get-Content (Join-Path $task 'task.json') -Raw | ConvertFrom-Json
foreach($item in $body.base_config_hashes.PSObject.Properties){if((Get-FileHash -Algorithm SHA256 -LiteralPath (Join-Path $repo $item.Name)).Hash.ToLowerInvariant() -ne $item.Value){throw 'Shared config drift'}}
$body | Add-Member -NotePropertyName source_commit -NotePropertyValue (git rev-parse HEAD)
$body | Add-Member -NotePropertyName verification_scope -NotePropertyValue 'source_age_fix_formal_plugin_basic_task'
$body | ConvertTo-Json -Depth 15 | Set-Content (Join-Path $task 'task.json') -Encoding utf8
$py='C:\Users\Liuziyi\AppData\Local\Python\pythoncore-3.14-64\python.exe'
$env:PYTHONDONTWRITEBYTECODE='1'
$env:PYTHONPATH='D:\30817\Adrone\AirsimAlgorithm-feature-wang\tmp\c_frontend_integration\runs\c_integration\venv\Lib\site-packages'
$env:AIRSIM_PYTHONCLIENT_PATH='D:\30817\Adrone\airsim\AirSim-main\PythonClient'
$env:PYTHONIOENCODING='utf-8';$env:AIRSIM_BOUNDED_PHYSICS_CADENCE='0';$env:UAV_PERCEPTION_REUSE='0';$env:UAV_MAPPING_SPOOL=''
$log=Join-Path $task 'Blocks_owned.log'
$game=Start-Process -FilePath 'D:\30817\UE_4.27\Engine\Binaries\Win64\UE4Editor.exe' -ArgumentList @(('"'+$project+'"'),'/Game/FlyingCPP/Maps/FlyingExampleMap','-game','-windowed','-ResX=1280','-ResY=720','-settings="D:\30817\Adrone\AirsimAlgorithm-git\configs\acceptance\settings_5.json"',('-abslog="'+$log+'"')) -WindowStyle Hidden -PassThru
@{pid=$game.Id;project=$project;engine_log=$log} | ConvertTo-Json | Set-Content (Join-Path $task 'owned_instance.json')
Write-Output ('TASK='+$task);Write-Output ('RUN='+$run)
& $py (Join-Path $stage 'five_runtime_preflight.py') $task 'runtime_preflight.json' $project
if($LASTEXITCODE -ne 0){throw 'Read-only preflight failed; no control submitted'}
$module=@((Get-Process -Id $game.Id).Modules | Where-Object ModuleName -eq 'UE4Editor-AirSim.dll')
$expected=Join-Path (Split-Path $project) 'Plugins\AirSim\Binaries\Win64\UE4Editor-AirSim.dll'
if($module.Count -ne 1 -or $module[0].FileName -ne $expected){throw 'Unexpected loaded plugin; no control submitted'}
@{loaded_dll=$expected;sha256=(Get-FileHash -Algorithm SHA256 -LiteralPath $expected).Hash;scope='formal_plugin_no_experimental_physics_cadence'} | ConvertTo-Json -Depth 12 | Set-Content (Join-Path $task 'native_identity.json')
& $py (Join-Path $repo 'scripts\run_swarm_acceptance.py') --settings-json configs/acceptance/settings_5.json --swarm-config (Join-Path $task 'swarm.yaml') --formation-config configs/acceptance/formation_5.yaml --map-manifest configs/operator/flying_example.json --map-label FlyingCPP/Maps/FlyingExampleMap --blocks-project $project --engine-log $log --test-fixture-json (Join-Path $task 'task.json') --output $run --duration 360 --confirm-simulation-clearance *> (Join-Path $task 'flight_console.txt')
$flightExit=$LASTEXITCODE
if(Test-Path (Join-Path $run 'summary.json')){Get-Content (Join-Path $run 'summary.json') -Raw | ConvertFrom-Json | Select-Object flight_acceptance_passed,elapsed_s,minimum_sampled_separation_m | ConvertTo-Json -Compress | Write-Output}
Write-Output 'Owned simulator remains open until lifecycle cleanup is independently verified.'
exit $flightExit

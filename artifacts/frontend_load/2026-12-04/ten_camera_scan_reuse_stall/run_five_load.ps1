param([ValidateSet(0,2,10)][int]$Cameras=0,[ValidateRange(0.01,1.0)][double]$CaptureUtilization=0.5,[switch]$PerceptionReuse)
$ErrorActionPreference='Stop'
$repo='D:\30817\Adrone\AirsimAlgorithm-git'
Set-Location -LiteralPath $repo
if((git status --porcelain)){throw 'Worktree must be clean before load trial'}
if(@(Get-CimInstance Win32_Process | Where-Object { $_.Name -eq 'UE4Editor.exe' }).Count -ne 0){throw 'Existing UE instance found'}
$stamp=Get-Date -Format 'yyyyMMdd_HHmmss'
$baseName='five_load_c'+$Cameras+'_'+$stamp
$task=Join-Path $repo ('runs\'+$baseName+'_task')
$run=Join-Path $repo ('runs\'+$baseName+'_live')
New-Item -ItemType Directory -Path $task -ErrorAction Stop | Out-Null
foreach($name in @('task.json','swarm.yaml','canonical_endpoint_report.json','endpoint_report.json')) { Copy-Item -LiteralPath (Join-Path $repo ('runs\five_basic_task_20261203\'+$name)) -Destination (Join-Path $task $name) }
$driver='D:\30817\Adrone\AirsimAlgorithm-feature-wang\tmp\geometric_tracking\frontend_load_fixture.py'
$body=Get-Content (Join-Path $task 'task.json') -Raw | ConvertFrom-Json
foreach($item in $body.base_config_hashes.PSObject.Properties) { if((Get-FileHash -Algorithm SHA256 -LiteralPath (Join-Path $repo $item.Name)).Hash.ToLowerInvariant() -ne $item.Value){throw 'Shared configuration changed'} }
$body | Add-Member -NotePropertyName load_stage -NotePropertyValue ('pointcloud_plus_'+$Cameras+'_camera_views')
$body | Add-Member -NotePropertyName capture_utilization -NotePropertyValue $CaptureUtilization
$body | Add-Member -NotePropertyName perception_reuse -NotePropertyValue $PerceptionReuse.IsPresent
$body | Add-Member -NotePropertyName source_commit -NotePropertyValue (git rev-parse HEAD)
$body | Add-Member -NotePropertyName observer_driver_sha256 -NotePropertyValue (Get-FileHash -Algorithm SHA256 -LiteralPath $driver).Hash
$body | ConvertTo-Json -Depth 15 | Set-Content (Join-Path $task 'task.json') -Encoding utf8
$ownedLog=Join-Path $task 'Blocks_owned.log'
$ueArgs=@('"D:\30817\Adrone\blocks\Blocks.uproject"','/Game/FlyingCPP/Maps/FlyingExampleMap','-game','-windowed','-ResX=1280','-ResY=720','-settings="D:\30817\Adrone\AirsimAlgorithm-git\configs\acceptance\settings_5.json"',('-abslog="'+$ownedLog+'"'))
$game=Start-Process -FilePath 'D:\30817\UE_4.27\Engine\Binaries\Win64\UE4Editor.exe' -ArgumentList $ueArgs -PassThru
@{pid=$game.Id;project='D:\30817\Adrone\blocks\Blocks.uproject';engine_log=$ownedLog} | ConvertTo-Json | Set-Content (Join-Path $task 'owned_instance.json')
Write-Output ('TASK='+$task)
Write-Output ('RUN='+$run)
$py='C:\Users\Liuziyi\AppData\Local\Python\pythoncore-3.14-64\python.exe'
$env:PYTHONDONTWRITEBYTECODE='1'
$env:PYTHONPATH='D:\30817\Adrone\AirsimAlgorithm-feature-wang\tmp\c_frontend_integration\runs\c_integration\venv\Lib\site-packages'
$env:AIRSIM_PYTHONCLIENT_PATH='D:\30817\Adrone\airsim\AirSim-main\PythonClient'
$env:PYTHONIOENCODING='utf-8'
$env:UAV_PERCEPTION_REUSE=if($PerceptionReuse.IsPresent){'1'}else{'0'}
& $py 'D:\30817\Adrone\AirsimAlgorithm-feature-wang\tmp\geometric_tracking\five_runtime_preflight.py' $task
if($LASTEXITCODE -ne 0){exit $LASTEXITCODE}
$front=Join-Path $task 'frontend_load'
$observerArgs=@(('"'+$driver+'"'),'--output',('"'+$front+'"'),'--spool',('"'+(Join-Path $task 'mapping\Drone1.scan.json')+'"'),'--cameras',[string]$Cameras,'--capture-utilization',$CaptureUtilization.ToString([Globalization.CultureInfo]::InvariantCulture))
$observer=Start-Process -FilePath $py -ArgumentList $observerArgs -WindowStyle Hidden -RedirectStandardOutput (Join-Path $task 'observer_console.txt') -RedirectStandardError (Join-Path $task 'observer_error.txt') -PassThru
@{pid=$observer.Id;role='read-only C API load observer'} | ConvertTo-Json | Set-Content (Join-Path $task 'observer_instance.json')
$deadline=[DateTime]::UtcNow.AddSeconds(30)
while(-not (Test-Path (Join-Path $front 'ready.json'))) {
    if($observer.HasExited){Get-Content (Join-Path $task 'observer_error.txt') -Tail 12;throw 'Observer startup failed; no flight requested'}
    if([DateTime]::UtcNow -gt $deadline){throw 'Observer readiness timed out; no flight requested'}
    Start-Sleep -Milliseconds 200
}
$env:UAV_MAPPING_SPOOL=Join-Path $task 'mapping'
$env:UAV_MAPPING_VEHICLE='Drone1'
try {
    & $py (Join-Path $repo 'scripts\run_swarm_acceptance.py') --settings-json configs/acceptance/settings_5.json --swarm-config (Join-Path $task 'swarm.yaml') --formation-config configs/acceptance/formation_5.yaml --map-manifest configs/operator/flying_example.json --map-label FlyingCPP/Maps/FlyingExampleMap --blocks-project 'D:\30817\Adrone\blocks\Blocks.uproject' --engine-log $ownedLog --test-fixture-json (Join-Path $task 'task.json') --output $run --duration 360 --confirm-simulation-clearance *> (Join-Path $task 'flight_console.txt')
    $flightExit=$LASTEXITCODE
} finally {
    New-Item -ItemType File -Path (Join-Path $front 'STOP') -Force | Out-Null
    if(-not $observer.WaitForExit(15000)){Write-Output 'Observer did not stop in 15s; left running, no force termination'}
}
if(Test-Path (Join-Path $run 'summary.json')) {
    $summary=Get-Content (Join-Path $run 'summary.json') -Raw | ConvertFrom-Json
    $summary | Select-Object flight_acceptance_passed,elapsed_s,formation_settled_frames,minimum_sampled_separation_m | ConvertTo-Json -Compress | Write-Output
}
Write-Output 'Simulator remains open pending explicit lifecycle verification.'
exit $flightExit

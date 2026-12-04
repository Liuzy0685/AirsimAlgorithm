$ErrorActionPreference='Stop'
$stage='D:\30817\Adrone\AirsimAlgorithm-feature-wang\tmp\geometric_tracking'
$base='D:\30817\Adrone\airsim\experiments\PhysicsCadencePerceptionLoad_20261204_resume_2106'
if(Test-Path -LiteralPath $base){throw 'Evidence directory already exists'}
if(@(Get-CimInstance Win32_Process | Where-Object Name -eq 'UE4Editor.exe').Count){throw 'An Unreal instance already exists'}
New-Item -ItemType Directory -Path $base | Out-Null
$env:PYTHONDONTWRITEBYTECODE='1'
$env:PYTHONPATH='D:\30817\Adrone\AirsimAlgorithm-feature-wang\tmp\c_frontend_integration\runs\c_integration\venv\Lib\site-packages'
$env:AIRSIM_PYTHONCLIENT_PATH='D:\30817\Adrone\airsim\AirSim-main\PythonClient'
$env:PYTHONIOENCODING='utf-8'
foreach($trial in @(@{label='off_A1';project='PhysicsCadenceSandbox'},@{label='on_B1';project='PhysicsCadenceSandbox'},@{label='on_B2';project='PhysicsCadenceSandbox'},@{label='off_A2';project='PhysicsCadenceSandbox'})) {
    $project='D:\30817\Adrone\airsim\experiments\'+$trial.project+'\Blocks.uproject'
    $folder=Join-Path $base $trial.label
    New-Item -ItemType Directory -Path $folder | Out-Null
    $log=Join-Path $folder 'Blocks_owned.log'
    $mode=if($trial.label.StartsWith('on_')){'1'}else{'0'}
    $env:AIRSIM_BOUNDED_PHYSICS_CADENCE=$mode
    $ueArgs=@(('"'+$project+'"'),'/Game/FlyingCPP/Maps/FlyingExampleMap','-game','-windowed','-ResX=1280','-ResY=720','-settings="D:\30817\Adrone\AirsimAlgorithm-git\configs\acceptance\settings_5.json"',('-abslog="'+$log+'"'))
    $game=Start-Process -FilePath 'D:\30817\UE_4.27\Engine\Binaries\Win64\UE4Editor.exe' -ArgumentList $ueArgs -WindowStyle Hidden -PassThru
    @{pid=$game.Id;project=$project;flight_requested=$false;physics_cadence_mode=$mode} | ConvertTo-Json | Set-Content (Join-Path $folder 'owned_instance.json')
    Write-Output ('GROUND_TRIAL='+$trial.label)
    & 'C:\Users\Liuziyi\AppData\Local\Python\pythoncore-3.14-64\python.exe' (Join-Path $stage 'fleet_perception_load_probe.py') $folder
    if($LASTEXITCODE -ne 0){throw 'Ground probe failed; instance left open for independent verification'}
    $module=@((Get-Process -Id $game.Id).Modules | Where-Object ModuleName -eq 'UE4Editor-AirSim.dll')
    if($module.Count -ne 1){throw 'Cannot identify loaded AirSim DLL; instance left open'}
    $expected=Join-Path (Split-Path $project) 'Plugins\AirSim\Binaries\Win64\UE4Editor-AirSim.dll'
    if($module[0].FileName -ne $expected){throw 'Loaded unexpected AirSim DLL; instance left open'}
    $nativeManifestName='physics_cadence_manifest.json'
    @{loaded_dll=$module[0].FileName;sha256=(Get-FileHash -Algorithm SHA256 -LiteralPath $expected).Hash;native_manifest=Get-Content (Join-Path (Split-Path $project) $nativeManifestName) -Raw | ConvertFrom-Json} | ConvertTo-Json -Depth 10 | Set-Content (Join-Path $folder 'native_identity.json')
    if(-not $game.CloseMainWindow()){throw 'Normal close not accepted'}
    if(-not $game.WaitForExit(20000)){throw 'Normal close incomplete; no force termination'}
    @{normal_close=$true;ground_and_api_off_verified=$true;pid=$game.Id} | ConvertTo-Json | Set-Content (Join-Path $folder 'closed_instance.json')
    if(-not (Select-String -LiteralPath $log -SimpleMatch ('AirSimPhysicsCadence mode='+$mode) -Quiet)){throw 'Runtime physics mode proof missing; ground instance already closed'}
}

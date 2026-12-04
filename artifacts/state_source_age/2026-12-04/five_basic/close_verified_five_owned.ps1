param([Parameter(Mandatory=$true)][string]$Run,[Parameter(Mandatory=$true)][string]$Task)
$ErrorActionPreference='Stop'
$stage='D:\30817\Adrone\AirsimAlgorithm-feature-wang\tmp\geometric_tracking'
$env:PYTHONDONTWRITEBYTECODE='1'
$env:PYTHONPATH='D:\30817\Adrone\AirsimAlgorithm-feature-wang\tmp\c_frontend_integration\runs\c_integration\venv\Lib\site-packages'
& 'C:\Users\Liuziyi\AppData\Local\Python\pythoncore-3.14-64\python.exe' (Join-Path $stage 'verify_five_postflight.py') $Run $Task
if($LASTEXITCODE -ne 0){throw 'Ground/API/lifecycle verification failed; instance left open'}
$owned=Get-Content -LiteralPath (Join-Path $Task 'owned_instance.json') -Raw | ConvertFrom-Json
$info=Get-CimInstance Win32_Process -Filter ('ProcessId='+$owned.pid)
if(-not $info -or $info.Name -ne 'UE4Editor.exe' -or -not $info.CommandLine.Contains($owned.project) -or -not $info.CommandLine.Contains($owned.engine_log)){throw 'Owned process identity mismatch'}
$game=Get-Process -Id $owned.pid
if(-not $game.CloseMainWindow()){throw 'Owned simulator refused normal close'}
if(-not $game.WaitForExit(30000)){throw 'Normal close has not completed; no forced termination'}
@{normal_close=$true;ground_and_api_off_verified=$true;all_five_lifecycle_cleanup_verified=$true;pid=$owned.pid;project=$owned.project} | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $Task 'closed_instance.json') -Encoding utf8
Write-Output 'Owned simulator normally closed after independent cleanup verification'

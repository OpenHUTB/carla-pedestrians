# 新采集目录的统一评估链: depth scale -> prep -> replay(EKF+scale) -> DINOv2 -> ft -> MATLAB NLM -> eval
$ErrorActionPreference = 'Continue'
$py = 'C:\Users\82540\AppData\Local\Programs\Python\Python312\python.exe'
$matlab = 'D:\matlab\matlab_2021b\bin\matlab.exe'
$root = 'D:\NLM_2026\repeat_exp'
$collector = 'D:\openhutb\carla-pedestrians\neuro\00_collect_data\IMU_Vision_Fusion_EKF.py'
$env:HF_HUB_OFFLINE = '1'
$env:TRANSFORMERS_OFFLINE = '1'
$env:EKF_OFFLINE = '1'

function Say($msg) { Write-Output ("{0}  {1}" -f (Get-Date -Format 'HH:mm:ss'), $msg) }

foreach ($tag in @('turn_s6', 'oneway_s1', 'turn_s1_rerun')) {
    $src = "$root\turn_runs\$tag"
    $dst = "$root\nlm_data\$tag"
    if (Test-Path "$dst\slam_results_scale_nlm\trajectories.mat") { Say "[$tag] done, skip"; continue }

    if (-not (Test-Path "$src\depth_scale.txt")) {
        Say "[$tag] 0/5 depth scale"
        $env:PYTHONPATH = "$root\pylib_cu"
        & $py "$root\scale_head_run.py" --name $tag --dir $src --device cuda --out "$root\scale_turn\$tag" *> "$root\$tag.scale.log"
        Say "[$tag] depth rows=$((Get-Content "$src\depth_scale.txt" -ErrorAction SilentlyContinue).Count)"
    }

    Say "[$tag] 1/5 prep"
    New-Item -ItemType Directory -Force -Path $dst | Out-Null
    foreach ($f in @('ground_truth.txt', 'visual_odometry.txt', 'aligned_imu.txt', 'depth_scale.txt', 'dataset_metadata.txt')) {
        Copy-Item "$src\$f" "$dst\$f" -Force -ErrorAction SilentlyContinue
    }
    if (-not (Test-Path "$dst\0001.png")) {
        $r = Start-Process -FilePath 'robocopy.exe' -ArgumentList @($src, $dst, '*.png', '/MT:16', '/NFL', '/NDL', '/NJH', '/NJS', '/nc', '/ns') -Wait -PassThru -NoNewWindow
        Say "[$tag] png copy rc=$($r.ExitCode)"
    }

    Say "[$tag] 2/5 replay EKF+scale"
    $env:PYTHONPATH = 'D:\carla\pylib'
    & $py $collector --replay $dst *> "$root\$tag.replay.log"
    Select-String -Path "$root\$tag.replay.log" -Pattern '\[REPLAY\]' | Select-Object -Last 2 | ForEach-Object { Write-Output $_.Line }

    Say "[$tag] 3/5 dinov2"
    $env:PYTHONPATH = "$root\pylib_cu"
    & $py "$root\embed_any.py" $dst --device cuda 2>&1 |
        Where-Object { $_ -notmatch 'Redirects are currently not supported|Loading weights' } |
        Select-Object -Last 1 | ForEach-Object { Write-Output $_ }

    Say "[$tag] 4/5 ft head"
    & $py "$root\ft_any.py" $dst --device cuda 2>&1 | Select-Object -Last 1 | ForEach-Object { Write-Output $_ }

    Say "[$tag] 5/5 matlab NLM"
    & $matlab -batch "cd('$root\nlm_run'); run_turn('$tag')" *> "$root\nlm_$tag.log"
    Say "[$tag] matlab exit=$LASTEXITCODE"

    Say "[$tag] eval"
    & $py "$root\eval_turn.py" $src "$tag-EKF" 400 500 2>&1 | ForEach-Object { Write-Output $_ }
    & $py "$root\eval_turn.py" $dst "$tag-SCALE" 400 500 2>&1 | ForEach-Object { Write-Output $_ }
}
Say 'ALL NEW PIPELINES DONE'

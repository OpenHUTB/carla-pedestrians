# 补 S2-off 消融: 对已跑完 S2-on 的新目录, 先保存 s2on, 再跑 run_p2s 得到 s2off
$ErrorActionPreference = 'Continue'
$root = 'D:\NLM_2026\repeat_exp'
$matlab = 'D:\matlab\matlab_2021b\bin\matlab.exe'

function Say($m) { Write-Output ("{0}  {1}" -f (Get-Date -Format 'HH:mm:ss'), $m) }

foreach ($tag in @('turn_s6', 'oneway_s1', 'turn_s1_rerun')) {
    $res = "$root\nlm_data\$tag\slam_results_scale_nlm"
    if (-not (Test-Path "$res\trajectories.mat")) { Say "[$tag] no S2on result yet, skip"; continue }
    if (Test-Path "$res\traj_s2off.mat") { Say "[$tag] s2off exists, skip"; continue }

    Copy-Item "$res\trajectories.mat" "$res\traj_s2on.mat" -Force -ErrorAction SilentlyContinue
    Copy-Item "$res\performance_report.txt" "$res\performance_report_s2on.txt" -Force -ErrorAction SilentlyContinue

    $log = "$root\nlm_${tag}_s2off.log"
    Say "[$tag] run_p2s start"
    $p = Start-Process -FilePath $matlab -ArgumentList @('-batch', "cd('$root\nlm_run'); run_p2s('$tag')") -NoNewWindow -PassThru -RedirectStandardOutput $log -RedirectStandardError "$root\nlm_${tag}_s2off.err.log"
    $deadline = (Get-Date).AddMinutes(25)
    while ((Get-Date) -lt $deadline) {
        Start-Sleep -Seconds 15
        if (Test-Path $log) {
            $txt = Get-Content $log -Raw -ErrorAction SilentlyContinue
            if ($txt -and $txt -match 'run_p2s done') { break }
        }
        if ($p.HasExited) { break }
    }
    Start-Sleep -Seconds 20
    if (-not $p.HasExited) { Stop-Process -Id $p.Id -Force -ErrorAction SilentlyContinue }
    Say "[$tag] run_p2s exit"

    Copy-Item "$res\trajectories.mat" "$res\traj_s2off.mat" -Force -ErrorAction SilentlyContinue
    Copy-Item "$res\performance_report.txt" "$res\performance_report_s2off.txt" -Force -ErrorAction SilentlyContinue
    Say "[$tag] s2off saved"
}
Say 'S2OFF ALL DONE'

<#
.SYNOPSIS
  Plan s7 test 5: docking sweep for the XStack Mini. Runs on the Windows host.
  For every (lateral offset x yaw offset) it starts the Unity player at the offset stage pose (-startPose),
  runs one docking trial in the ROS container (tools/mini_sim/dock_trial.py), then kills the player.

.DESCRIPTION
  Prerequisite in the container (once, left running for the whole sweep):
    roslaunch amr_navigation mini_bringup.launch sim:=true
  (ROS-TCP endpoint on port 10000, laser TF, scan filter). No move_base / velocity_gate needed.
  Results: catkin_ws/src/amr_navigation/tools/mini_sim/results/dock_sweep.csv (+ one roslaunch log and one
  player log per trial). One "RESULT test=dock_trial ..." line per trial is echoed here.

.EXAMPLE
  pwsh -File dock_sweep.ps1 -Package package_3 -WheelOdom 0 -Tag gt
  pwsh -File dock_sweep.ps1 -Package package_3 -WheelOdom 1 -Tag wheel -Lats 0,10 -Yaws 0
#>
param(
    [string]$Package = "package_3",
    # Comma-separated strings: "pwsh -File" passes "-Lats 0,10" as ONE string, which a [double[]] cannot bind
    [string]$Lats = "0,5,-5,10,-10,15,-15",
    [string]$Yaws = "0,2,-2,4,-4",
    [int]$WheelOdom = 0,
    [double]$ScanNoise = 0.0,
    [double]$TimeScale = 1.0,
    [string]$Tag = "",
    [string]$PickLevel = "",
    [string]$Player = "",
    [string]$Container = "ros1_amr_core",
    [int]$TrialTimeout = 180,
    [string]$PalletTopic = ""
)
$ErrorActionPreference = "Stop"

$here = Split-Path -Parent $MyInvocation.MyCommand.Path
if (-not $Player) {
    # tools/mini_sim -> amr_navigation -> src -> catkin_ws -> CollaborativeAMRStockerization -> workspace root
    $root = (Resolve-Path (Join-Path $here "..\..\..\..\..\..")).Path
    $Player = Join-Path $root "Unity\.build\mini_arena\MiniArena.exe"
}
if (-not (Test-Path $Player)) { throw "Unity player not found: $Player (build it with MiniPlayerBuild.Build)" }
if (-not $Tag) { $Tag = "wheel$WheelOdom" }
$results = Join-Path $here "results"
New-Item -ItemType Directory -Force $results | Out-Null

$ros = "source /opt/ros/noetic/setup.bash; source /catkin_ws/devel/setup.bash; cd /catkin_ws/src/amr_navigation/tools/mini_sim"
function Invoke-Ros([string]$cmd) {
    docker exec $Container bash -lc "$ros; $cmd"
}

# The endpoint must already be up in the container
$nodes = Invoke-Ros "rosnode list 2>/dev/null"
if (-not ($nodes -match "unity_endpoint")) {
    throw "No /unity_endpoint in the container. Start: roslaunch amr_navigation mini_bringup.launch sim:=true"
}

$inv = [System.Globalization.CultureInfo]::InvariantCulture
$LatList = @($Lats -split '[,\s]+' | Where-Object { $_ -ne '' } | ForEach-Object { [double]::Parse($_, $inv) })
$YawList = @($Yaws -split '[,\s]+' | Where-Object { $_ -ne '' } | ForEach-Object { [double]::Parse($_, $inv) })
# Only one player may be connected: a leftover one would interleave its ground truth with this trial's
Get-Process MiniArena -ErrorAction SilentlyContinue | Stop-Process -Force
$total = $LatList.Count * $YawList.Count; $n = 0; $passed = 0
foreach ($yaw in $YawList) {
    foreach ($lat in $LatList) {
        $n++
        $pose = (Invoke-Ros "python3 dock_trial.py $Package --lat-mm $lat --yaw-deg $yaw --print-start-pose" | Select-Object -Last 1).Trim()
        if ($pose -notmatch '^-?[\d.]+,-?[\d.]+,-?[\d.]+$') { throw "bad start pose from dock_trial.py: '$pose'" }
        $playerLog = Join-Path $results ("player_{0}_lat{1}_yaw{2}_{3}.log" -f $Package, $lat, $yaw, $Tag)
        $playerArgs = @("-batchmode", "-nographics", "-logFile", "`"$playerLog`"", "-startPose", $pose,
                        "-wheelOdom", "$WheelOdom", "-scanNoise", "$ScanNoise", "-obstacle", "0", "-timeScale", "$TimeScale")
        Write-Host ("[{0}/{1}] {2} lat {3} mm yaw {4} deg -> startPose {5}" -f $n, $total, $Package, $lat, $yaw, $pose)
        $proc = Start-Process -FilePath $Player -ArgumentList $playerArgs -PassThru -WindowStyle Hidden
        try {
            $extra = ""
            if ($PickLevel) { $extra += " --pick-level $PickLevel" }
            if ($PalletTopic) { $extra += " --pallet-topic $PalletTopic" }
            $out = Invoke-Ros "python3 dock_trial.py $Package --lat-mm $lat --yaw-deg $yaw --tag $Tag --timeout $TrialTimeout$extra 2>&1 | grep '^RESULT'"
            $line = ($out | Select-Object -Last 1)
            Write-Host $line
            if ($line -match ' ok=True') { $passed++ }
        }
        finally {
            if (-not $proc.HasExited) { Stop-Process -Id $proc.Id -Force }
            Start-Sleep -Seconds 2
        }
    }
}
Write-Host ("RESULT test=dock_sweep package={0} tag={1} passed={2} total={3}" -f $Package, $Tag, $passed, $total)

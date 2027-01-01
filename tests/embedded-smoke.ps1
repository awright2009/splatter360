# Exercise runtime-loaded dependencies with an actual 360 video.
param([Parameter(Mandatory)][string]$Video,
      [string]$Bin="dist/bin",
      [ValidateSet("cpu","cuda")][string]$Device="cpu",
      [ValidateSet("global","incremental")][string]$Mapper="incremental",
      [int]$Start=0)
$ErrorActionPreference="Stop"
$exe=(Resolve-Path "$Bin/splatter360.exe").Path
$clip=(Resolve-Path $Video).Path
$out=Join-Path $env:TEMP ("s360-"+[guid]::NewGuid().ToString()+".ply")
$saved=@{}
try {
    foreach($key in "PATH","SPLATTER360_COLMAP","SPLATTER360_TRAINER","MKL_THREADING_LAYER"){
        $saved[$key]=[Environment]::GetEnvironmentVariable($key)
        [Environment]::SetEnvironmentVariable($key,$null)
    }
    $env:PATH="$env:SystemRoot\System32;$env:SystemRoot"
    & $exe -i $clip -o $out --start $Start --duration 4 --fixed --fps 3 --view-size 512 --device $Device --mapper $Mapper --threads 6 --iterations 30 --max-gaussians 50000
    if($LASTEXITCODE -ne 0 -or !(Test-Path $out)){throw "Reconstruction failed. See $out.work"}
    $sfm=(Get-Content "$out.work/report.json" -Raw|ConvertFrom-Json).sfm
    if($sfm.backend -ne "embedded COLMAP 4.2.1" -or $sfm.registered_frames -lt 3 -or $sfm.points -lt 1){throw "Invalid reconstruction in $out.work"}
    Write-Output "Verified $out"
} finally {
    foreach($key in $saved.Keys){[Environment]::SetEnvironmentVariable($key,$saved[$key])}
}

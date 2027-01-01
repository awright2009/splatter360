# Collect native DLL imports without distributing the COLMAP executable or GUI.
param([Parameter(Mandatory)] [string]$Prefix,
      [Parameter(Mandatory)] [string]$Bin,
      [string]$Dumpbin="dumpbin.exe")
$ErrorActionPreference='Stop'
$Bin=(Resolve-Path $Bin).Path
$dir=Join-Path $Prefix 'Library/bin'
$pending=[Collections.Generic.Queue[string]]::new()
$pending.Enqueue("$Bin/splatter360.exe")
$seen=@{}
while($pending.Count){
    $file=$pending.Dequeue()
    $key=[IO.Path]::GetFileName($file)
    if($seen[$key]){continue}
    $seen[$key]=$true
    $imports=& $Dumpbin /nologo /dependents $file
    if($LASTEXITCODE){throw "Cannot inspect $file"}
    $deps=@($imports|ForEach-Object {if($_ -match '^\s+([\w.+-]+\.dll)\s*$'){$Matches[1]}})
    if($key -in 'libblas.dll','liblapack.dll','libcblas.dll'){
        $deps+=@(& $Dumpbin /nologo /exports $file |ForEach-Object {if($_ -match 'forwarded to ([\w.-]+\.dll)\.'){$Matches[1]}}|Sort-Object -Unique)
    }
    # MKL chooses a dispatch library based on the host CPU at run time.
    if($key -like 'mkl_rt*.dll'){
        $deps+=@(Get-ChildItem "$dir/mkl_*.dll" -Name |Where-Object {$_ -match '^mkl_(core|intel_thread|sequential|def|avx\w*|mc[0-9]+)\.'})
    }
    foreach($name in $deps){
        if($seen[$name] -or $name -match '^(api-ms-|ext-ms-|nvcuda\.|nvapi64\.)'){continue}
        $to=Join-Path $Bin $name
        $from=Join-Path $dir $name
        if(!(Test-Path -LiteralPath $to)){
            if(Test-Path -LiteralPath $from){
                Copy-Item -LiteralPath $from -Destination $to
            }elseif(Test-Path -LiteralPath "$env:SystemRoot/System32/$name"){continue}
            else{throw "Missing dependency $name needed by $key"}
        }
        $pending.Enqueue($to)
    }
}
Write-Output "Checked $($seen.Count) application binaries."


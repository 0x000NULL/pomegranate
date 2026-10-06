# M12 S3: tools/bench/ab.sh pinned to one logical CPU (default 4, on the
# 9950X3D's V-cache CCD). Unpinned, Windows moves the emulation thread between
# the two CCDs and the God of War II spread is 21-30 fps; pinned it is ~1%.
#   powershell -File tools/bench/ab_pinned.ps1 A.exe B.exe [-N 3] [-Gs "--gs null"] [-Mask 0x10]
param([Parameter(Mandatory)][string]$A, [Parameter(Mandatory)][string]$B, [int]$N = 3,
      [string]$Gs = "--gs null", [long]$Mask = 0x10)
$ErrorActionPreference = "Continue"
Set-Location (Split-Path -Parent (Split-Path -Parent $PSScriptRoot))
New-Item -ItemType Directory -Force runs\bench\tmp | Out-Null
function Bench([string]$exe, [string[]]$argv) {
    $out = "runs\bench\tmp\ab_pinned.txt"
    $p = Start-Process -FilePath $exe -ArgumentList $argv -PassThru -NoNewWindow -RedirectStandardOutput $out `
         -RedirectStandardError "runs\bench\tmp\ab_pinned.err"
    $p.ProcessorAffinity = [IntPtr]$Mask
    $p.WaitForExit()
    ((Get-Content $out | Select-String "^fps|^low1|^state_hash") -join " ")
}
$gsArgs = $Gs -split " "
$gow = @("bench", "`"roms\God of War II .chd`"", "--load-state", "runs\bench\gow21200.state", "--frames", "600", "--jit") + $gsArgs
$kh = @("bench", "`"roms\Kingdom Hearts II.chd`"", "--input", "tests\regress\SLUS-21005\input.txt",
        "--mc1", "runs\bench\tmp\ab.ps2", "--load-state", "runs\bench\kh28200.state", "--frames", "600", "--jit") + $gsArgs
for ($i = 1; $i -le $N; $i++) {
    foreach ($e in @($A, $B)) {
        "r$i gow2 $(Split-Path -Leaf $e): $(Bench $e $gow)"
        Remove-Item -Force runs\bench\tmp\ab.ps2 -ErrorAction SilentlyContinue
        "r$i kh2  $(Split-Path -Leaf $e): $(Bench $e $kh)"
    }
}

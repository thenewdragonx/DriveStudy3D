# Execute after a successful CUDA build. Run separately on GTX 1650 and RTX 3060.
param([string]$BuildDir="build/windows-cuda",[string]$OutputDir="benchmark-results",[int]$GpuIndex=0)
$ErrorActionPreference="Stop"
$bin=Join-Path $BuildDir "Release"
if (!(Test-Path (Join-Path $bin "cuda_benchmark.exe"))) {$bin=$BuildDir}
New-Item -ItemType Directory -Force $OutputDir | Out-Null
$stamp=Get-Date -Format "yyyyMMdd-HHmmss"
$base=Join-Path $OutputDir $stamp
& nvidia-smi -i $GpuIndex --query-gpu=index,uuid,name,driver_version,memory.total --format=csv | Out-File -Encoding utf8 "$base-gpu.txt"
if ($LASTEXITCODE -ne 0) { throw "GPU index unavailable" }
$uuid=(& nvidia-smi -i $GpuIndex --query-gpu=uuid --format=csv,noheader).Trim()
if ($LASTEXITCODE -ne 0 -or !$uuid.StartsWith("GPU-")) { throw "GPU UUID unavailable" }
$oldVisible=$env:CUDA_VISIBLE_DEVICES
try {
$env:CUDA_VISIBLE_DEVICES=$uuid
& (Join-Path $bin "batch_tests.exe") | Tee-Object -FilePath "$base-tests.txt"
if ($LASTEXITCODE -ne 0) { throw "Batch checks failed" }
& (Join-Path $bin "cuda_benchmark.exe") --require-gpu 1> "$base-cuda.csv" 2> "$base-cuda.txt"
if ($LASTEXITCODE -ne 0) { throw "CUDA not validated; see $base-cuda.txt" }
& (Join-Path $bin "traffic_benchmark.exe") | Out-File -Encoding utf8 "$base-traffic.csv"
if ($LASTEXITCODE -ne 0) { throw "Traffic benchmark failed" }
Write-Host "Reports: $base-*"

} finally { $env:CUDA_VISIBLE_DEVICES=$oldVisible }

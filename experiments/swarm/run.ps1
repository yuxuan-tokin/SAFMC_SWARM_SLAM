$ErrorActionPreference="Stop"
Set-Location $PSScriptRoot
$env:Path="$HOME/miniforge3/envs/cde1302-laptop/Library/bin;$env:Path"
$lib="../../components/nanoslam"
$files=(Get-Content "$lib/CMakeLists.txt" | Select-String '^    [a-z].*\.c$').Line.Trim() | ForEach-Object { Join-Path $lib $_ }
New-Item -ItemType Directory -Force build | Out-Null
gcc -O2 -shared "-Wl,--export-all-symbols" "-I$lib" "-I$lib/icp" "-I$lib/ls-slam" -I../../main host.c ../../main/motion_history.c $files -lwinpthread -o build/host.dll
if ($LASTEXITCODE) { throw "Build failed" }
python simulate.py > build/trace.txt
if ($LASTEXITCODE) { throw "Simulation failed" }
if (Test-Path build/imageio_ffmpeg) {
    python -c "import sys; sys.path.insert(0,'build'); import runpy; runpy.run_path('video.py',run_name='__main__')"
} else {
    python video.py
}
if ($LASTEXITCODE) { throw "Video failed" }

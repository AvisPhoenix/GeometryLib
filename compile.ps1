# Default values
$BuildType = "Release"
$RmBuild = $true
$BuildBenchmarks = "OFF"

# Parse arguments
foreach ($arg in $args) {
    switch ($arg) {
        "D" { $BuildType = "Debug" }
        "R" { $BuildType = "Release" }
        "-update" { $RmBuild = $false }
        "--update" { $RmBuild = $false }
        "B" { $BuildBenchmarks = "ON" }
        "-bench" { $BuildBenchmarks = "ON" }
        "--bench" { $BuildBenchmarks = "ON" }
        "-benchmark" { $BuildBenchmarks = "ON" }
        "--benchmark" { $BuildBenchmarks = "ON" }
    }
}

# Cleanup build directory if requested
if ($RmBuild -and (Test-Path "build")) {
    Write-Host "Cleaning up build directory..." -ForegroundColor Cyan
    Remove-Item -Recurse -Force "build"
}

if (-not (Test-Path "build")) {
    Write-Host "Configuring for $BuildType (Benchmarks: $BuildBenchmarks)..." -ForegroundColor Cyan
    cmake -DCMAKE_BUILD_TYPE=$BuildType -DBUILD_BENCHMARKS=$BuildBenchmarks -S . -B build
} else {
    cmake -DBUILD_BENCHMARKS=$BuildBenchmarks -S . -B build
}



# Build
Write-Host "Building..." -ForegroundColor Cyan
cmake --build build

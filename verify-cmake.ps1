$ErrorActionPreference='Stop'
Push-Location $PSScriptRoot
try {
    $cmake=(Get-Command cmake -ErrorAction Stop).Source
    $ctest=(Get-Command ctest -ErrorAction Stop).Source
    $base=Join-Path (Get-Location) 'build/cmake_verify_v06'
    $sdk=Join-Path $base 'sdk'
    function Check { if($LASTEXITCODE -ne 0){throw 'CMake verification command failed'} }
    & $cmake -S . -B "$base/core" -DCMAKE_BUILD_TYPE=Release -DAETHER_BUILD_APPS=OFF; Check
    & $cmake --build "$base/core" --config Release; Check
    & $ctest --test-dir "$base/core" -C Release --output-on-failure; Check
    & $cmake --install "$base/core" --config Release --prefix $sdk; Check
    & $cmake -S examples/consumer -B "$base/consumer" "-DCMAKE_PREFIX_PATH=$sdk" -DCMAKE_BUILD_TYPE=Release; Check
    & $cmake --build "$base/consumer" --config Release; Check
    & $ctest --test-dir "$base/consumer" -C Release --output-on-failure; Check
    Write-Host 'PASS CMake SDK install and installed consumer'
}finally{Pop-Location}

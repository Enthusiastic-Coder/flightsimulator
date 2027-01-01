# Windows x64 build and reproduction

Use an x64 Visual Studio Developer PowerShell. Installed VS 18 Community has Common7\Tools\VsDevCmd.bat for a developer command prompt. The handover cache records MSVC 14.52.37025 x64, C++17, Qt 6.11.3 msvc2022_64, Ninja and RelWithDebInfo. Check local CMakeCache.txt rather than assuming another kit is compatible. Preserve the baseline executable and deployed assets before rebuilding. Run from the repository root.

For an ordinary disconnected build, skip evidence setup and the log pipelines. Build on C: with `cmake --build build/perf-relwithdebinfo --parallel 4` in the configured developer shell. Start the executable with its deployment directory as the working directory. Only the following logged calibration workflow needs the evidence root.

```powershell
Set-Location C:\Project\GIT\FlightSimulator
git status --short --branch
git submodule status
git -C sdk status --short
$qt = 'C:\Qt\6.11.3\msvc2022_64'
$env:Path = "C:\Qt\Tools\CMake_64\bin;C:\Qt\Tools\Ninja;$qt\bin;$env:Path"
Get-Command cl,cmake,ninja,ctest
$build = Join-Path $PWD 'build\perf-relwithdebinfo'
$exe = Join-Path $build 'FlightSimulator.exe'
# Verify the drive and reserves per docs/calibration/STORAGE_MANAGEMENT.md first.
$evidence = python tools/calibration_root.py --output
if ($LASTEXITCODE) { throw 'Defer calibration. Ordinary builds and startup do not need an evidence root.' }
$fresh = Join-Path $evidence ('Scratch_' + (Get-Date -Format yyyyMMdd_HHmmss_fff))
New-Item -ItemType Directory -Path $fresh -ErrorAction Stop
if (Test-Path $exe) { Get-FileHash $exe -Algorithm SHA256 }
cmake -S . -B $build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo "-DCMAKE_PREFIX_PATH=$qt"
if ($LASTEXITCODE) { throw 'Configure failed' }
cmake --build $build --parallel 4 2>&1 | Tee-Object "$fresh\Build.log"
if ($LASTEXITCODE) { throw 'Build failed' }
Get-FileHash $exe -Algorithm SHA256
ctest --test-dir $build -N
ctest --test-dir $build --output-on-failure 2>&1 | Tee-Object "$fresh\CTest.log"
if ($LASTEXITCODE) { throw 'Inspect CTest.log' }
Start-Process -FilePath $exe -WorkingDirectory $build -Wait
```

The last line opens the interactive simulator. For a separate Debug tree, use `cmake -S . -B build/debug-ninja -G Ninja -DCMAKE_BUILD_TYPE=Debug "-DCMAKE_PREFIX_PATH=$qt"` then `cmake --build build/debug-ninja`. BUILDING.md also describes the Visual Studio multi-config generator. Do not mix generators or architectures in one tree.

CMake requires SDK headers, checked-out OpenAL and Assimp x64 dependencies, GLM 1.x or pinned 1.0.3 fallback (offline FETCHCONTENT_SOURCE_DIR_GLM), Qt Widgets and OpenGL. Check submodule availability without changing the SDK. CMake copies Assimp32.dll, OpenAL32.dll, assets and shaders and invokes windeployqt without compiler runtime. Verify x64 MSVC runtime, Qt DLLs, platforms/qwindows.dll, graphics driver and FFmpeg for export. See [assets](ASSET_LOCATIONS.md).

## Focused examples

Use a fresh absolute destination per invocation. GUI fixtures require an interactive Windows desktop. Inspect the [inventory](calibration/TEST_INVENTORY.md). Use [4F-A](next-stage/STAGE_4F_A_BRIEF.md) for the structural control sequence.

```powershell
& $exe --structural-contact-test
& $exe --force-measurement-test
& $exe --tyre-test
& "$build\WheelBalanceTests.exe"
& $exe --atmosphere-validation "$fresh\Atmosphere"
& $exe --a380-clean-calibration "$fresh\Clean"
& $exe --runtime-flow-test "$fresh\Tyres" --circle Audi --heathrow --circle-run --tyre-study
& $exe --runtime-flow-test "$fresh\Reverse" --circle Audi --heathrow --circle-run --tyre-study --reverse-order
& $exe --runtime-flow-test "$fresh\Benchmark" --circle Audi --heathrow --circle-run --bench
python tests/CircularReferences.py "$fresh\References"
```

Check exit status and output after each. Replace Audi with A320, A380, SR22 or Harrier for supported circular fixtures. Omit --tyre-study to reproduce the historical suite. For a completed stop-A run generate a summary from one telemetry directory containing *_Leaves.csv.

```powershell
$leaf = Get-ChildItem "$fresh\stop-A" -Recurse -Filter '*_Leaves.csv' | Select-Object -First 1
if (!$leaf) { throw 'Missing leaf evidence' }
python tests/report_structural_contact.py $leaf.DirectoryName "$fresh\StructuralSummary.csv"
```

Historical Methods scripts may hardcode source paths. Read before adapting to scratch. The original documentation pass did not rebuild. See SESSION_HANDOVER for the later 4F-A image. See [archive procedure](calibration/STORAGE_MANAGEMENT.md).

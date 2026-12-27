# 从交接包内的当前源码构建，不烧录，不连接硬件。
Push-Location (Join-Path $PSScriptRoot '../BalanceLab')
try {
$ErrorActionPreference='Stop'
$settings=Get-Content .vscode/settings.json -Raw|ConvertFrom-Json
$cmake=$settings.'cmake.cmakePath'
if(Test-Path -LiteralPath $cmake){ $env:PATH=$settings.'cmake.environment'.PATH+';'+$env:PATH } else { $cmake='cmake' }
& $cmake -S . -B build/GroundFeedback -G Ninja '-DCMAKE_TOOLCHAIN_FILE=cmake/balance-arm.cmake' '-DCMAKE_BUILD_TYPE=Debug' '-DCMAKE_C_FLAGS=-DGROUND_KP25 -DGROUND_DZ -DGROUND_KD1 -DGROUND_FEEDBACK'
if($LASTEXITCODE){throw 'configure'}
& $cmake --build build/GroundFeedback | Select-String 'warning|error|FLASH|RAM:'
if($LASTEXITCODE){throw 'build'}

$hash=(Get-FileHash build/GroundFeedback/BalanceLab.bin).Hash
"BIN SHA256 $hash"
if($hash -ne '84671AC0453C76CE3EE7FE7CBCC75182DCA97FE7A3C1040FC8AE553805AC1875'){Write-Warning 'Binary differs from the recorded release.'}
} finally { Pop-Location }

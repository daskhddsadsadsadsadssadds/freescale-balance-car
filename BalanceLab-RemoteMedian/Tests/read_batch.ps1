param([double]$WheelMm=0,[switch]$CheckOnly)
# WheelMm 是轮周长（毫米），留空时只报告净转数。
$ErrorActionPreference='Stop'
Push-Location (Split-Path $PSScriptRoot)
try {
    $gcc=((Select-String build/HC05/CMakeCache.txt -Pattern '^BALANCE_ARM_GCC:').Line -split '=')[1]
    $sym=& ($gcc.Replace('gcc.exe','nm.exe')) -S build/HC05/BalanceLab.elf | Select-String ' [bB] drive_batch$'
    if(!$sym){throw "Missing batch symbol"}
    if($sym.Line -notmatch '^(2000[0-9a-f]{4})\s+00000408\s+'){throw 'Check ELF layout'}
    $addr='0x'+$Matches[1]
    $cli=(Get-ChildItem C:/ST -Recurse -Filter STM32_Programmer_CLI.exe | Select-Object -First 1).FullName
    if(!$cli){throw 'Missing CLI'}
    if($CheckOnly){Write-Output "ELF batch $addr, 1032 bytes";return}
    $snap=foreach($i in 1,2){
        $log=& $cli -c port=SWD sn=37FF71064E573436638D1443 mode=HOTPLUG freq=1000 -r32 $addr 1032
        if($LASTEXITCODE){throw ($log -join ' ')}
        $log -join [Environment]::NewLine
    }
    $path='Tests/Data/BatchRaw-'+(Get-Date -Format 'yyyyMMdd-HHmmss-fff')
    ($snap -join '===NEXT===') | node Tests/batch_report.cjs $addr $path $WheelMm
    if($LASTEXITCODE){throw 'Invalid snapshot'}
    Write-Output "$path.md"
} finally { Pop-Location }


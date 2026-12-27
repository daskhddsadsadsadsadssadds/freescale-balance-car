# 落地短测：启动 + 密集心跳 + 监控 + 停止（单次连续执行）
$ErrorActionPreference = 'SilentlyContinue'
$cli = 'C:/ST/STM32CubeIDE_1.19.0/STM32CubeIDE/plugins/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.200.202503041107/tools/bin/STM32_Programmer_CLI.exe'
$probe = 'sn=37FF71064E573436638D1443'

function Write-Key([string]$code) {
    & $cli -c port=SWD $probe mode=HOTPLUG freq=1000 -w32 0x20000244 $code -nv 2>&1 | Out-Null
}
function Read-Hex([string]$addr, [int]$count) {
    $lines = & $cli -c port=SWD $probe mode=HOTPLUG freq=1000 -r8 $addr $count 2>&1
    $raw = ($lines | Where-Object { $_ -match '^\s*0x[0-9A-Fa-f]+\s*:' } | ForEach-Object { ($_ -split ':')[1].Trim() }) -join ' '
    return ($raw -replace '\s', '')
}
function Get-Result {
    $hex = Read-Hex '0x20000368' 40
    if ($hex.Length -lt 80) { return $null }
    $b = New-Object byte[] 40
    for ($i=0; $i -lt 40; $i++) { $b[$i] = [Convert]::ToByte($hex.Substring($i*2,2), 16) }
    return @{result=[BitConverter]::ToUInt32($b,0); driving=$b[24]}
}
function Get-PWM {
    $hex = Read-Hex '0x40012C34' 8
    if ($hex.Length -lt 16) { return @{ccr1=0; ccr4=0} }
    $b = New-Object byte[] 8
    for ($i=0; $i -lt 8; $i++) { $b[$i] = [Convert]::ToByte($hex.Substring($i*2,2), 16) }
    return @{ccr1=[BitConverter]::ToUInt16($b,0); ccr4=[BitConverter]::ToUInt16($b,4)}
}

# 1. 启动
Write-Key '0x47504435'
Start-Sleep -Milliseconds 150

# 2. 心跳 + 监控（每 150ms 心跳，总共 4 秒）
$t = [Diagnostics.Stopwatch]::StartNew()
$log = @()
while ($t.ElapsedMilliseconds -lt 4000) {
    Write-Key '0x53575032'
    $s = Get-Result
    $p = Get-PWM
    if ($null -ne $s) {
        $log += "t=$($t.ElapsedMilliseconds) result=$($s.result) driving=$($s.driving) ccr1=$($p.ccr1) ccr4=$($p.ccr4)"
        if ($s.result -ne 0 -and $s.result -ne 1) { break }
    }
    Start-Sleep -Milliseconds 100
}

# 3. 停止
Write-Key '0x53575033'
"=== 监控日志 ==="
$log | ForEach-Object { $_ }
"=== 已停止 ==="

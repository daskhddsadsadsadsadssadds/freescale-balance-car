# PowerShell 7。只从已停机的 GroundFeedback 读取硬件日志，不发控制命令。
# -SelfTest 仅使用模拟记录，无需连接主板。
param([switch]$SelfTest)
$ErrorActionPreference='Stop'
function Convert-WheelTrace([byte[]]$Bytes) {
    if (!$Bytes.Length -or $Bytes.Length % 16) {throw 'Incomplete wheel trace'}
    for($i=0;$i -lt $Bytes.Length;$i+=16) {
        $w=0..7 | ForEach-Object {[BitConverter]::ToUInt16($Bytes,$i+2*$_)}
        # 高字节为带符号的上一周期指令，低字节为方向引脚电平。
        $left=[BitConverter]::ToInt16($Bytes,$i+10) -shr 8
        $right=[BitConverter]::ToInt16($Bytes,$i+12) -shr 8
        [pscustomobject]@{
            ms=$w[0]; tim2=$w[1]; tim3=$w[2]; ccr1=$w[3]; ccr4=$w[4]
            left_cmd=$left; right_cmd=$right
            left_dir=$w[5] -band 255; right_dir=$w[6] -band 255
            enable_mask=$w[7]
        }
    }
}
if($SelfTest) {
    $data=[byte[]](10,0,255,255,1,0,248,1,248,1,2,186,1,70,15,0)
    $test=@(Convert-WheelTrace ($data+[byte[]]::new(16)))
    $r=$test[0]
    if($test.Count -ne 2 -or $r.tim2 -ne 65535 -or $r.ccr1 -ne 504 -or
       $r.left_cmd -ne -70 -or $r.right_cmd -ne 70 -or $r.left_dir -ne 2 -or
       $r.right_dir -ne 1 -or $r.enable_mask -ne 15 -or $test[1].left_cmd -ne 0){
       throw 'Wheel trace decoder failed'
    }
    'PASS offline decoder'
    return
}
$ErrorActionPreference='Stop'
$cli='C:/ST/STM32CubeIDE_1.19.0/STM32CubeIDE/plugins/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.200.202503041107/tools/bin/STM32_Programmer_CLI.exe'
$probe='sn=37FF71064E573436638D1443'
function Read-BoardBytes([string]$addr,[int]$count){
 $lines=& $cli -c port=SWD $probe mode=HOTPLUG freq=1000 -r8 $addr $count
 if($LASTEXITCODE -or ($lines -join ' ') -notmatch 'Device ID\s*:\s*0x410'){throw ($lines -join ' ')}
 $raw=($lines | Where-Object {$_ -match '^\s*0x[0-9A-Fa-f]+\s*:'} | ForEach-Object {($_ -split ':')[1].Trim()}) -join ' '
 $b=[Convert]::FromHexString(($raw -replace '\s',''))
 if($b.Length -ne $count){throw 'unexpected read size'}
 return ,$b
}
[byte[]]$check=(Read-BoardBytes '0x08000000' 32768)+(Read-BoardBytes '0x08008000' 12120)
if([Convert]::ToHexString([Security.Cryptography.SHA256]::HashData($check)) -ne '84671AC0453C76CE3EE7FE7CBCC75182DCA97FE7A3C1040FC8AE553805AC1875'){throw 'Readback mismatch'}
function Read-Sweep {
 $b=Read-BoardBytes '0x20000244' 393
 return [pscustomobject]@{
  key=[BitConverter]::ToUInt32($b,0);result=[BitConverter]::ToUInt32($b,292)
  halt=$b[392];bench=$b[320];mode=$b[332];angle=[BitConverter]::ToSingle($b,364);rate=[BitConverter]::ToSingle($b,368);acc=[BitConverter]::ToSingle($b,372)
  l=[BitConverter]::ToSingle($b,380);r=[BitConverter]::ToSingle($b,384);pl=[BitConverter]::ToInt16($b,388);pr=[BitConverter]::ToInt16($b,390)
 }
}

function Assert-Idle {
    $f=Read-Sweep
    $cc=Read-BoardBytes '0x40012C34' 16
    if ($f.key -or $f.mode -or $f.result -lt 2 -or $f.pl -or $f.pr -or
        [BitConverter]::ToUInt32($cc,0) -or [BitConverter]::ToUInt32($cc,12)){
        throw 'No stopped test'
    }
}
Assert-Idle
$count=[BitConverter]::ToUInt32((Read-BoardBytes '0x20002800' 4),0)
if($count -lt 1 -or $count -gt 300){throw 'Invalid wheel trace size'}
$rows=Convert-WheelTrace (Read-BoardBytes '0x20001540' ($count*16))
Assert-Idle
if($count -ne [BitConverter]::ToUInt32((Read-BoardBytes '0x20002800' 4),0)){throw 'Trace changed'}
$path=Join-Path $PSScriptRoot ('Data/wheel-full-'+(Get-Date -Format yyyyMMdd-HHmmss)+'.csv')
$rows | Export-Csv -LiteralPath $path -Encoding utf8NoBOM -NoTypeInformation -NoClobber
$path

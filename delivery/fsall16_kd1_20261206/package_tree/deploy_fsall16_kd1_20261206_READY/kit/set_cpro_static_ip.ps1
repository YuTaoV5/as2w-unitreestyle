# 把 CPRO 的 WiFi 地址固定下来（HarmonyOS wifi 配置里的静态 IP）
#
# 为什么需要：CPRO 的 wlan0 地址是路由器 DHCP 分的，每次上电都换
#   （实测 11-23 .77/.40、11-26 .143/.146、11-27 .158、11-28 .172）。
#   固定后 + WiFi 入口的自动取址（cpro_find.ps1）双保险，插不插 USB 都不用找 IP。
#
# 改的是什么：CPRO 的 /data/service/el1/public/wifi/device_config.conf，
#   把 <WifiDeviceConfigIp> 段从 assignMethod=0(DHCP) 改成 1(STATIC) 并写入地址。
#   这是 HarmonyOS wifi 框架自己的持久化配置，重启后由框架读入。
#
# 风险与兜底（务必看）：
#   - 静态地址只适用于 192.168.10.x 网段。换到别的网段（例如便携路由 192.168.8.x）
#     会连不上 WiFi，需要插 USB 跑 -Revert 回滚。
#   - 改之前自动备份：本机 logs\wifi_config_backup\<时间>\ 与设备
#     /data/local/tmp/as2w_field/wifi_backup\<时间>\ 各一份。
#   - 写入后把配置文件设成只读（chmod 444），防止 CPRO 关机时 wifi 服务把内存里的
#     旧 DHCP 配置写回去；重启验证成功后脚本会恢复 664。
#   - USB 通道始终是回滚通道，本脚本不 kill/start hdc、不 tmode。
#
# 用法：
#   .\set_cpro_static_ip.ps1 -Status                 # 只看当前地址/配置（只读）
#   .\set_cpro_static_ip.ps1 -Apply                  # 改成 192.168.10.180（会二次确认）
#   .\set_cpro_static_ip.ps1 -Apply -Yes -Reboot     # 改完立刻重启 CPRO
#   .\set_cpro_static_ip.ps1 -Verify                 # 重启后核对（wlan0 + TCP 8710）
#   .\set_cpro_static_ip.ps1 -Revert -Reboot         # 回滚到最近一次备份并重启
#
# 先用 USB 跑；改完重启约 1 分钟，CPRO 回来后 -Verify 应打印 wlan0 = 目标地址。
[CmdletBinding()]
param(
    [string]$Ip = '192.168.10.180',
    [string]$Gateway = '192.168.10.1',
    [int]$PrefixLength = 24,
    [string]$Target = '',
    [switch]$Apply,
    [switch]$Revert,
    [switch]$Verify,
    [switch]$Status,
    [switch]$Reboot,
    [switch]$Yes
)

$ErrorActionPreference = 'Stop'
$Root = $PSScriptRoot
$Hdc = Join-Path $Root 'hdc\hdc.exe'
if (-not (Test-Path $Hdc)) { throw "缺少 $Hdc" }
. (Join-Path $Root 'cpro_find.ps1')

# ---------- 选目标：显式 -Target > USB > 自动取址 ----------
if (-not $Target) {
    if (Test-CproUsbConnected -Hdc $Hdc) {
        $Target = $script:CproUsbTarget
    } else {
        $found = Find-CproWifiIp -Hdc $Hdc -Root $Root -Port 8710
        if (-not $found) { throw '找不到 CPRO：插上 USB 数据线再跑本脚本。' }
        $Target = "${found}:8710"
    }
}
Write-Host "CPRO 目标：$Target" -ForegroundColor Cyan

function Invoke-CproShell {
    param([string]$Command)
    @(& $Hdc -t $Target shell $Command 2>&1 | ForEach-Object { [string]$_ })
}

function Get-CproWlanIp {
    $raw = (Invoke-CproShell 'ip -4 -br a show wlan0') -join "`n"
    $m = [regex]::Match($raw, '(\d{1,3}(?:\.\d{1,3}){3})/')
    if ($m.Success) { return $m.Groups[1].Value }
    return ''
}

function Get-RemoteConfText {
    param([string]$Path = '/data/service/el1/public/wifi/device_config.conf')
    return ((Invoke-CproShell "cat $Path") -join "`n")
}

function Set-ConfKey {
    param([string]$Text, [string]$Key, [string]$Value)
    $pattern = '(?m)^(\s*)' + [regex]::Escape($Key) + '=.*$'
    if ($Text -notmatch $pattern) { throw "CPRO 配置里找不到键：$Key（文件格式可能变了，先 -Status 看看）" }
    return [regex]::Replace($Text, $pattern, { param($m) $m.Groups[1].Value + $Key + '=' + $Value })
}

# ---------- Status ----------
if ($Status -or -not ($Apply -or $Revert -or $Verify)) {
    Write-Host ''
    Write-Host '=== 当前状态 ===' -ForegroundColor Cyan
    Write-Host ("wlan0 IPv4      : " + (Get-CproWlanIp))
    $conf = Get-RemoteConfText
    ($conf -split "`n") | Where-Object {
        $_ -match 'assignMethod|ipAddress\.address\.(addressIpv4|family)|ipAddress\.prefixLength|gateway\.(addressIpv4|family)|dnsServer1\.addressIpv4'
    } | ForEach-Object { Write-Host ("  " + $_.Trim()) }
    Write-Host ("8710 监听       : " + ((Invoke-CproShell 'netstat -ltnp 2>/dev/null | grep 8710') -join ' '))
    $wk = (Invoke-CproShell 'cat /data/service/el1/public/wifi/sta_randomMac.conf 2>/dev/null') -join "`n"
    $mm = [regex]::Match($conf, '(?m)^\s*macAddress=(\S+)')
    if ($mm.Success) { Write-Host ("wlan0 MAC       : " + $mm.Groups[1].Value) }
    Write-Host ''
    Write-Host '本机备份目录（新到旧）：' -ForegroundColor Cyan
    $bk = Join-Path $Root 'logs\wifi_config_backup'
    if (Test-Path $bk) {
        Get-ChildItem $bk -Directory | Sort-Object Name -Descending | Select-Object -First 5 |
            ForEach-Object { Write-Host ('  ' + $_.FullName) }
    } else {
        Write-Host '  （还没有备份）'
    }
    if (-not ($Apply -or $Revert -or $Verify)) { exit 0 }
}

# ---------- Apply ----------
if ($Apply) {
    Write-Host ''
    Write-Host "准备把 CPRO 的 WiFi 固定为 $Ip/$PrefixLength（网关 $Gateway，静态）。" -ForegroundColor Yellow
    Write-Host '注意：换到非 192.168.10.x 网段会连不上 WiFi，需要插 USB 跑 -Revert。' -ForegroundColor Yellow
    if (-not $Yes) {
        $ans = (Read-Host '确认输入 YES 继续').Trim()
        if ($ans -ne 'YES') { Write-Host '已取消。' -ForegroundColor Yellow; exit 2 }
    }

    $ts = Get-Date -Format 'yyyyMMdd-HHmmss'
    $localDir = Join-Path $Root "logs\wifi_config_backup\$ts"
    New-Item -ItemType Directory -Force -Path $localDir | Out-Null

    $remoteBk = "/data/local/tmp/as2w_field/wifi_backup/$ts"
    Invoke-CproShell "mkdir -p $remoteBk" | Out-Null
    foreach ($f in @('device_config.conf', 'wifi_config.conf', 'sta_randomMac.conf')) {
        $src = "/data/service/el1/public/wifi/$f"
        & $Hdc -t $Target file recv $src $localDir | Out-Null
        Invoke-CproShell "cp $src $remoteBk/" | Out-Null
    }
    Write-Host "备份：$localDir" -ForegroundColor Green
    Write-Host "      设备 $remoteBk" -ForegroundColor DarkGray

    $confPath = '/data/service/el1/public/wifi/device_config.conf'
    $text = Get-RemoteConfText -Path $confPath
    if (-not $text) { throw '读不到 device_config.conf' }

    $origMode = (((Invoke-CproShell "stat -c '%a' $confPath") -join '').Trim())
    Write-Host "原文件权限：$origMode"

    $text = Set-ConfKey -Text $text -Key 'wifiIpConfig.assignMethod' -Value '1'
    $text = Set-ConfKey -Text $text -Key 'wifiIpConfig.staticIpAddress.ipAddress.address.family' -Value '1'
    $text = Set-ConfKey -Text $text -Key 'wifiIpConfig.staticIpAddress.ipAddress.address.addressIpv4' -Value $Ip
    $text = Set-ConfKey -Text $text -Key 'wifiIpConfig.staticIpAddress.ipAddress.prefixLength' -Value "$PrefixLength"
    $text = Set-ConfKey -Text $text -Key 'wifiIpConfig.staticIpAddress.gateway.family' -Value '1'
    $text = Set-ConfKey -Text $text -Key 'wifiIpConfig.staticIpAddress.gateway.addressIpv4' -Value $Gateway
    $text = Set-ConfKey -Text $text -Key 'wifiIpConfig.staticIpAddress.dnsServer1.family' -Value '1'
    $text = Set-ConfKey -Text $text -Key 'wifiIpConfig.staticIpAddress.dnsServer1.addressIpv4' -Value $Gateway

    if (-not $text.EndsWith("`n")) { $text += "`n" }
    $localNew = Join-Path $localDir 'device_config.conf.new'
    [System.IO.File]::WriteAllText($localNew, $text, (New-Object System.Text.UTF8Encoding($false)))
    Write-Host "已生成新配置：$localNew"

    $remoteNew = '/data/local/tmp/as2w_field/device_config.conf.new'
    & $Hdc -t $Target file send $localNew $remoteNew | Out-Null
    Invoke-CproShell "cat $remoteNew > $confPath" | Out-Null
    # 防关机时 wifi 服务把内存里的旧配置写回：先设只读；-Verify 通过后恢复。
    Invoke-CproShell "chmod 444 $confPath" | Out-Null
    Invoke-CproShell 'sync' | Out-Null

    $after = Get-RemoteConfText -Path $confPath
    $ok = ($after -match "wifiIpConfig\.assignMethod=1") -and
          ($after -match [regex]::Escape("wifiIpConfig.staticIpAddress.ipAddress.address.addressIpv4=$Ip")) -and
          ($after -match "wifiIpConfig\.staticIpAddress\.ipAddress\.prefixLength=$PrefixLength")
    if (-not $ok) { throw '写入后回读校验失败：配置不是预期内容，先 -Status 检查，必要时 -Revert。' }
    Write-Host '写入并回读校验通过（assignMethod=1 + 地址 + 前缀）。' -ForegroundColor Green

    if ($Reboot) {
        Write-Host '重启 CPRO（约 60–90 s 回来）...' -ForegroundColor Yellow
        Invoke-CproShell 'reboot' | Out-Null
        Start-Sleep -Seconds 3
        Write-Host '已发出重启。等 CPRO 回来后运行：.\set_cpro_static_ip.ps1 -Verify' -ForegroundColor Yellow
    } else {
        Write-Host '下一步：断电重启 CPRO（或加 -Reboot 让脚本重启），然后运行 -Verify。' -ForegroundColor Yellow
    }
    exit 0
}

# ---------- Verify ----------
if ($Verify) {
    Write-Host ''
    Write-Host '=== 核对固定 IP ===' -ForegroundColor Cyan
    # CPRO 刚回来时 USB 需要时间枚举，最多等 120 s
    for ($i = 0; $i -lt 40; $i++) {
        if (Test-CproUsbConnected -Hdc $Hdc) { break }
        Start-Sleep -Seconds 3
    }
    if (-not (Test-CproUsbConnected -Hdc $Hdc)) {
        # USB 没回来就用自动取址走 WiFi
        $found = Find-CproWifiIp -Hdc $Hdc -Root $Root -Port 8710
        if ($found) { $Target = "${found}:8710" }
    }
    $wlan = Get-CproWlanIp
    $conf = Get-RemoteConfText
    $am = [regex]::Match($conf, '(?m)^\s*wifiIpConfig\.assignMethod=(\d+)')
    Write-Host ("wlan0 IPv4 : " + $wlan)
    Write-Host ("assignMethod: " + $(if ($am.Success) { $am.Groups[1].Value } else { '?' }) + "（1=静态，0=DHCP）")

    $tcp = Test-CproTcpPort -Ip $Ip -Port 8710 -TimeoutMs 1500
    Write-Host ("TCP $Ip`:8710 : " + $tcp)

    if ($wlan -eq $Ip -and $tcp) {
        Write-Host 'PASS：CPRO 的 WiFi 已经是固定地址，上下电不用再找 IP。' -ForegroundColor Green
        # 验证通过后把配置权限恢复可写，之后 wifi 服务的保存才会生效
        Invoke-CproShell "chmod 664 /data/service/el1/public/wifi/device_config.conf" | Out-Null
        Set-CproIpCache -Root $Root -Ip $Ip
        exit 0
    }
    Write-Host 'FAIL：静态地址没有生效。' -ForegroundColor Red
    Write-Host '  处理：插 USB 跑 .\set_cpro_static_ip.ps1 -Revert -Reboot 回到 DHCP；' -ForegroundColor Yellow
    Write-Host '        或者只靠 wifi_entry.ps1 的自动取址（缓存/USB/网段扫描）继续用。' -ForegroundColor Yellow
    exit 1
}

# ---------- Revert ----------
if ($Revert) {
    $bkRoot = Join-Path $Root 'logs\wifi_config_backup'
    if (-not (Test-Path $bkRoot)) { throw "没有备份目录 $bkRoot" }
    $last = Get-ChildItem $bkRoot -Directory | Sort-Object Name -Descending | Select-Object -First 1
    if (-not $last) { throw '没有可回滚的备份' }
    Write-Host "回滚到：$($last.FullName)" -ForegroundColor Yellow
    if (-not $Yes) {
        $ans = (Read-Host '确认输入 YES 继续').Trim()
        if ($ans -ne 'YES') { Write-Host '已取消。' -ForegroundColor Yellow; exit 2 }
    }
    $confPath = '/data/service/el1/public/wifi/device_config.conf'
    Invoke-CproShell "chmod 664 $confPath" | Out-Null
    $r = '/data/local/tmp/as2w_field/device_config.revert'
    & $Hdc -t $Target file send (Join-Path $last.FullName 'device_config.conf') $r | Out-Null
    Invoke-CproShell "cat $r > $confPath" | Out-Null
    Invoke-CproShell 'sync' | Out-Null
    Write-Host '已恢复备份（assignMethod 回到 DHCP）。重启后生效。' -ForegroundColor Green
    if ($Reboot) {
        Write-Host '重启 CPRO ...' -ForegroundColor Yellow
        Invoke-CproShell 'reboot' | Out-Null
    } else {
        Write-Host '下一步：重启 CPRO 让 DHCP 配置生效。' -ForegroundColor Yellow
    }
    exit 0
}

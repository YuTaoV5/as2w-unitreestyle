# 户外 WiFi 入口（笔记本 -> CPRO 的 8710 无线链路）
#
# 作用：取址 -> TCP 预检 -> hdc tconn -> 校验 root shell -> 调用 run_outdoor_session.ps1
# 目的：双击 `户外启动_WiFi.cmd` 就能走 WiFi，不用记 IP 和命令行。
# 取址（2026-11-30）：先试固定地址 192.168.10.180:8710；不通再走
#   上次成功的地址 -> USB 直读 wlan0 -> 本网段扫 TCP 8710，三个都不用时才回落到人工输入。
#
# 设计约束（沿用项目现场规则）：
#   - 本脚本对 hdc 完全只读：不 kill、不 start、不 tconn -remove、不 tmode。
#   - 默认只跑只读 DryRun（-Go 才运动会话，仍会二次确认 -ConfirmMotion）。
#   - ping 不作为连通判据，只认 TCP 8710（本机与 CPRO 都可能不回 ICMP）。
#   - 固定地址优先，但不写死为唯一判据：换网段时仍能自动找回来。
#
# 用法：
#   .\wifi_entry.ps1                          # 只读 DryRun（自动取址）
#   .\wifi_entry.ps1 -Ip 192.168.10.158       # 指定地址（USB 不在时用）
#   .\wifi_entry.ps1 -Go -MonitorSeconds 900  # 运动会话
#   .\wifi_entry.ps1 -ListDeploys             # 只列 CPRO 上可用部署
#   .\wifi_entry.ps1 -ScanOnly                # 只找地址并打印，不连接、不发动作
#
[CmdletBinding()]
param(
    [switch]$Go,
    [int]$MonitorSeconds = 0,
    [string]$Ip = '',
    [switch]$ScanOnly,
    [string]$RiseExit = 'descend',
    [switch]$SkipNetApply,
    [switch]$ListDeploys,
    [switch]$Detach,
    [switch]$ConfirmMotion,
    [string]$FlatstepExitWheelDq = '',
    [string]$FlatstepRiseExitWheelDq = '',
    [string]$HsVxLimit = '',
    [string]$HsWzLimit = ''
)

$ErrorActionPreference = 'Stop'
$Root = $PSScriptRoot
$Hdc = Join-Path $Root 'hdc\hdc.exe'
$UsbTarget = '0123456789ABCDEF'
$Port = 8710

if (-not (Test-Path $Hdc)) { throw "缺少 $Hdc —— 请用交付副本里的本目录（应自带 hdc\hdc.exe）" }
# 自动取址模块（缓存 / USB / 本网段扫描），见同目录 cpro_find.ps1
. (Join-Path $Root 'cpro_find.ps1')

function Get-TargetLines {
    @(& $Hdc list targets -v 2>&1 | ForEach-Object { ([string]$_).Trim() } | Where-Object { $_ })
}
function Find-Connected([string]$Target) {
    Get-TargetLines | Where-Object {
        $_ -match [regex]::Escape($Target) -and $_ -match 'Connected'
    } | Select-Object -First 1
}

Write-Host ''
Write-Host '=== 户外 WiFi 入口（笔记本 -> CPRO:8710） ===' -ForegroundColor Cyan

# ---------- 1. 取址 ----------
# 2026-11-30 operator request: try the pinned CPRO address 192.168.10.180 FIRST.
# The CPRO wlan0 was fixed to 192.168.10.180 on 2026-11-28 (survives power
# cycles). If that TCP 8710 check fails (different router/subnet or a re-flash),
# fall back to the proven automatic discovery: cached IP -> USB-read wlan0 ->
# local /24 scan for TCP 8710.
$PreferredIp = '192.168.10.180'
if (-not $Ip) {
    Write-Host "[1/4] 优先固定地址 ${PreferredIp}:${Port} ..."
    $prefTcp = $false
    for ($i = 0; $i -lt 2; $i++) {
        $prefTcp = (Test-NetConnection -ComputerName $PreferredIp -Port $Port -WarningAction SilentlyContinue).TcpTestSucceeded
        if ($prefTcp) { break }
        Start-Sleep -Seconds 1
    }
    if ($prefTcp) {
        $Ip = $PreferredIp
        Write-Host '      固定地址 TCP 8710 通，直接使用。' -ForegroundColor Green
    } else {
        Write-Host '      固定地址不通，转自动取址（记忆地址 -> USB 直读 -> 本网段扫 TCP 8710）...'
        $Ip = Find-CproWifiIp -Hdc $Hdc -Root $Root -Port $Port
    }
}

if ($ScanOnly) {
    if ($Ip) {
        Write-Host "CPRO_IP=$Ip" -ForegroundColor Green
        exit 0
    }
    Write-Host '没找到 CPRO（USB 没插、网段扫描也没命中）。' -ForegroundColor Yellow
    exit 2
}

if (-not $Ip) {
    Write-Host ''
    Write-Host '取址三选一：' -ForegroundColor Yellow
    Write-Host '   a) 插上 USB 数据线重跑本入口（自动读取 wlan0，最省事）'
    Write-Host '   b) 路由器管理页看 CPRO 的 DHCP 地址（主机名/CPRO 的 MAC）'
    Write-Host '   c) 本机 `arp -a` 里看 192.168.10.x 的新设备'
    Write-Host ''
    $Ip = (Read-Host '自动取址失败，请手工输入 CPRO 的 WiFi IP（直接回车退出）').Trim()
    if (-not $Ip) { Write-Host '已退出。' -ForegroundColor Yellow; exit 2 }
}

# 允许直接粘 "IP:端口"
$Ip = $Ip.Trim()
if ($Ip -match '^(\d{1,3}(?:\.\d{1,3}){3}):(\d+)$') {
    $IpOnly = $Matches[1]; $Port = [int]$Matches[2]
} else {
    $IpOnly = $Ip
}
$Target = "${IpOnly}:${Port}"

# ---------- 2. TCP 预检（只认 8710） ----------
Write-Host "[2/4] TCP 预检 ${Target} ..."
$tcp = $false
for ($i = 0; $i -lt 3; $i++) {
    $tcp = (Test-NetConnection -ComputerName $IpOnly -Port $Port -WarningAction SilentlyContinue).TcpTestSucceeded
    if ($tcp) { break }
    Start-Sleep -Seconds 1
}
if (-not $tcp) {
    Write-Host "      TCP ${Port} 不通。" -ForegroundColor Red
    Write-Host '     排查顺序（每条都只读）：'
    Write-Host '       1) 笔记本 WiFi 是否连到和 CPRO 同一个路由器？  ipconfig 看本机 IPv4 是否 192.168.10.x'
    Write-Host '       2) IP 是不是过期的？ CPRO 重启后 DHCP 会换地址——插 USB 重跑本入口自动取址'
    Write-Host '       3) CPRO 是否上电/刚重启还在起 WiFi？ 等 60 s 再试'
    Write-Host '       4) 拔插 USB 不影响 WiFi；本脚本不会 kill/start hdc（现场规则）'
    exit 3
}
Write-Host '      TCP 8710 通（ping 不通属正常，不作判据）' -ForegroundColor Green

# ---------- 3. tconn + 校验 ----------
Write-Host "[3/4] hdc 连接 ${Target} ..."
if (Find-Connected $Target) {
    Write-Host '      已是 Connected，无需重复 tconn'
} else {
    $connOut = @(& $Hdc tconn $Target 2>&1 | ForEach-Object { ([string]$_).Trim() } | Where-Object { $_ })
    $connOut | ForEach-Object { Write-Host "      $_" }
}

$online = $false
for ($i = 0; $i -lt 12; $i++) {
    if (Find-Connected $Target) { $online = $true; break }
    Start-Sleep -Milliseconds 800
}
if (-not $online) {
    Write-Host "      目标 ${Target} 未进入 Connected。" -ForegroundColor Red
    Write-Host '      本脚本不自动重启 hdc（现场规则）。手工排查：'
    Write-Host '        .\hdc\hdc.exe list targets -v'
    Write-Host '        .\hdc\hdc.exe kill -r  ;  .\hdc\hdc.exe start -r   # 只有你能判断时才做'
    exit 4
}
Write-Host '      Connected' -ForegroundColor Green

$idOut = @(& $Hdc -t $Target shell "id" 2>&1 | ForEach-Object { [string]$_ })
if (($idOut -join ' ') -notmatch 'uid=0\(root\)') {
    Write-Host "      警告：WiFi shell 未返回 root：$($idOut -join ' | ')" -ForegroundColor Yellow
} else {
    # 记住本次成功的地址：下次上电先用它，CPRO 没换址就不用扫描
    Set-CproIpCache -Root $Root -Ip $IpOnly
    Write-Host "      已记住 $IpOnly（写在 cpro_last_ip.txt，下次先用它）" -ForegroundColor DarkGray
}

# 链路质量（户外判断距离用）
$wRaw = @(& $Hdc -t $Target shell "sed -n 3p /proc/net/wireless" 2>&1 | ForEach-Object { [string]$_ })
$wm = [regex]::Match(($wRaw -join ' '), 'wlan0:\s+\S+\s+(\S+)\.\s+(-?\d+)\.')
if ($wm.Success) {
    $qual = $wm.Groups[1].Value
    $lvl = [int]$wm.Groups[2].Value
    $color = if ($lvl -le -75) { 'Red' } elseif ($lvl -le -67) { 'Yellow' } else { 'Green' }
    Write-Host ("      链路：quality={0} RSSI={1} dBm" -f $qual, $lvl) -ForegroundColor $color
    if ($lvl -le -75) { Write-Warning '信号很弱：户外可能随时掉线，建议缩短距离或换路由器位置。' }
    elseif ($lvl -le -67) { Write-Warning '信号偏弱：靠近路由器再试，或准备 USB 回退。' }
}

if (Find-Connected $UsbTarget) {
    Write-Host '      提示：USB 与 WiFi 并存。本入口所有 hdc 命令都带 -t，不会选错目标；' -ForegroundColor DarkGray
    Write-Host '            要做纯 WiFi 验证时拔掉 USB 数据线即可（拔线不会影响已建立的 WiFi 链路）。' -ForegroundColor DarkGray
}

# ---------- 4. 调用现场入口 ----------
$deployName = 'auto'
if ($ListDeploys) {
    Write-Host '[4/4] 只列 CPRO 上的可用部署 ...'
    & (Join-Path $Root 'run_outdoor_session.ps1') -ListDeploys -DeployName $deployName -Target $Target
    exit $LASTEXITCODE
}

$motion = ($Go -or $ConfirmMotion)
# 注意：这里必须用【哈希表】splat（@params），不能用字符串数组 splat。
# 字符串数组 splat 时 run_outdoor_session.ps1 的 [int]$MonitorSeconds 会被当成
# 第一个位置参数吃掉第一个字符串（如 '-DryRun' → 转换失败）。2026-11-27 实测。
$params = @{
    DeployName     = 'auto'
    Target         = $Target
    RiseExit       = $RiseExit
    MonitorSeconds = $MonitorSeconds
}
if ($motion) {
    if ($MonitorSeconds -le 0) { $params['MonitorSeconds'] = 900 }
    Write-Host "[4/4] 运动会话（monitor=$($params['MonitorSeconds'])s）。A/start/B/Y 键位以会话脚本 step6 打印为准。" -ForegroundColor Yellow
    Write-Host '      停止运动只能用原厂遥控器 X 或物理急停；Ctrl+C 不是运动急停。' -ForegroundColor Yellow
    $params['ConfirmMotion'] = $true
} else {
    if ($MonitorSeconds -le 0) { $params['MonitorSeconds'] = 20 }
    Write-Host "[4/4] 只读 DryRun（monitor=$($params['MonitorSeconds'])s，无运动）..."
    $params['DryRun'] = $true
}
if ($FlatstepExitWheelDq) { $params['FlatstepExitWheelDq'] = $FlatstepExitWheelDq }
if ($FlatstepRiseExitWheelDq) { $params['FlatstepRiseExitWheelDq'] = $FlatstepRiseExitWheelDq }
if ($HsVxLimit) { $params['HsVxLimit'] = $HsVxLimit }
if ($HsWzLimit) { $params['HsWzLimit'] = $HsWzLimit }
if ($SkipNetApply) { $params['SkipNetApply'] = $true }
if ($Detach -and $motion) { $params['Detach'] = $true }

# run_outdoor_session.ps1 用 `exit` 结束，PowerShell 脚本的退出码不会进 $LASTEXITCODE
# （那只是原生命令的），所以从它的输出里抓 FIELD_RC=<n>，同时把输出实时回显。
# 注意：dry-run 时 step2 因狗未上电打 FATAL、rc 非 0 是【预期】，看 FIELD_RC 与 F 段说明。
$rc = 1
try {
    $sessionOut = @(& (Join-Path $Root 'run_outdoor_session.ps1') @params 2>&1 | ForEach-Object {
        $line = [string]$_
        Write-Host $line
        $line
    })
} catch {
    Write-Host ''
    Write-Host "会话脚本报错（未启动）：$($_.Exception.Message)" -ForegroundColor Red
    exit 1
}
$m = [regex]::Matches(($sessionOut -join "`n"), 'FIELD_RC=(-?\d+)')
if ($m.Count -gt 0) { $rc = [int]$m[$m.Count - 1].Groups[1].Value }

Write-Host ''
if ($rc -eq 0) {
    Write-Host "完成：FIELD_RC=0（目标 $Target）。日志已回拉到本包 logs\。" -ForegroundColor Green
} elseif ($rc -eq 5) {
    Write-Host "FIELD_RC=5：LowState 没数据——狗没上电或 eth0 机器人链路没通（WiFi 链路本身是好的）。" -ForegroundColor Yellow
    Write-Host "确认狗上电、USB 侧能读到 1 kHz LowState 后再跑本入口。" -ForegroundColor Yellow
} else {
    Write-Host "会话退出码 FIELD_RC=$rc（目标 $Target）。按上面的 FATAL 行排查。" -ForegroundColor Yellow
}
Write-Host "重拉/查看会话：.\拉取日志.ps1 -Target $Target -List" -ForegroundColor DarkGray
exit $rc

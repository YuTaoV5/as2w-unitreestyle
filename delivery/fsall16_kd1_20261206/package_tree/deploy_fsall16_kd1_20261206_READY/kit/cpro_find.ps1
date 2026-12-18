# CPRO WiFi 地址自动发现（共享模块，被 wifi_entry.ps1 / 拉取日志.ps1 / run_outdoor_session.ps1 点引用）
#
# 为什么需要它：CPRO 的 wlan0 地址由路由器 DHCP 分配，每次上下电都可能变
#   （实测：11-23 .77/.40，11-26 .143/.146，11-27 .158，11-28 .172）。
#   本模块让入口脚本自己把地址找出来，操作员不用再开路由器后台或敲 IP。
#
# 取址顺序（谁先成功用谁）：
#   1) 上次成功用过的地址（包根 cpro_last_ip.txt，命中前先做 TCP 8710 预检）
#   2) USB 数据线在位：直接从 CPRO 读 wlan0（最准，一次 shell 就够）
#   3) 本机所在 /24 网段扫 TCP 8710（USB 不在时的主力，约 2–4 s）
#   4) 都不中 → 返回 $null，由调用方提示人工输入
#
# 现场规则（与入口脚本一致）：
#   - 只读：不 kill/start hdc、不 tconn -remove、不 tmode、不改 CPRO 任何配置。
#   - ping 不作连通判据（CPRO 与路由器都可能不回 ICMP），只认 TCP 8710。
#   - 扫描只发 TCP SYN，不登录、不发数据。
#
# 用法：
#   . (Join-Path $PSScriptRoot 'cpro_find.ps1')
#   $ip = Find-CproWifiIp -Hdc $Hdc -Root $Root -Port 8710
#   Set-CproIpCache -Root $Root -Ip $ip      # 记住本次成功的地址

$script:CproUsbTarget = '0123456789ABCDEF'
$script:CproCacheName = 'cpro_last_ip.txt'

function Get-CproTargetLines {
    param([string]$Hdc)
    @(& $Hdc list targets -v 2>&1 | ForEach-Object { ([string]$_).Trim() } | Where-Object { $_ })
}

function Test-CproUsbConnected {
    param([string]$Hdc)
    if (-not $Hdc -or -not (Test-Path $Hdc)) { return $false }
    $lines = Get-CproTargetLines -Hdc $Hdc
    [bool]($lines | Where-Object {
        $_ -match [regex]::Escape($script:CproUsbTarget) -and $_ -match 'Connected'
    })
}

# USB 在位时直接读 CPRO 的 wlan0 地址（最可靠的取址方式）
function Read-CproWlanIpViaUsb {
    param([string]$Hdc)
    if (-not (Test-CproUsbConnected -Hdc $Hdc)) { return $null }
    $raw = @(& $Hdc -t $script:CproUsbTarget shell "ip -4 -br a show wlan0" 2>&1 | ForEach-Object { [string]$_ })
    $m = [regex]::Match(($raw -join "`n"), '(\d{1,3}(?:\.\d{1,3}){3})/')
    if ($m.Success) { return $m.Groups[1].Value }
    return $null
}

function Get-CproIpCachePath {
    param([string]$Root)
    Join-Path $Root $script:CproCacheName
}

function Get-CproCachedIp {
    param([string]$Root)
    $p = Get-CproIpCachePath -Root $Root
    if (-not (Test-Path -LiteralPath $p)) { return $null }
    $v = @(Get-Content -LiteralPath $p -TotalCount 1 -ErrorAction SilentlyContinue)[0]
    if (-not $v) { return $null }
    $v = ([string]$v).Trim()
    if ($v -match '^(\d{1,3}(?:\.\d{1,3}){3})') { return $Matches[1] }
    return $null
}

function Set-CproIpCache {
    param([string]$Root, [string]$Ip)
    try {
        $p = Get-CproIpCachePath -Root $Root
        [System.IO.File]::WriteAllText($p, "$Ip`r`n", (New-Object System.Text.UTF8Encoding($false)))
    } catch {
        # 缓存写不进去不影响现场使用，只影响下次少扫一次
    }
}

# 单地址 TCP 预检（只认 8710；ping 不可靠）
function Test-CproTcpPort {
    param([string]$Ip, [int]$Port = 8710, [int]$TimeoutMs = 800)
    $c = New-Object System.Net.Sockets.TcpClient
    try {
        $iar = $c.BeginConnect($Ip, $Port, $null, $null)
        if ($iar.AsyncWaitHandle.WaitOne($TimeoutMs, $false)) {
            $c.EndConnect($iar)
            return $true
        }
        return $false
    } catch {
        return $false
    } finally {
        try { $c.Close() } catch { }
    }
}

# 本机所有 Up 网卡的 /24 候选地址（跳过本机自身、回环、169.254 自配置）
function Get-CproLanScanTargets {
    $list = New-Object System.Collections.Generic.List[string]
    $seen = @{}
    foreach ($ni in [System.Net.NetworkInformation.NetworkInterface]::GetAllNetworkInterfaces()) {
        if ($ni.OperationalStatus -ne [System.Net.NetworkInformation.OperationalStatus]::Up) { continue }
        if ($ni.NetworkInterfaceType -eq [System.Net.NetworkInformation.NetworkInterfaceType]::Loopback) { continue }
        $props = $ni.GetIPProperties()
        if (-not $props) { continue }
        foreach ($ua in $props.UnicastAddresses) {
            if ($ua.Address.AddressFamily -ne [System.Net.Sockets.AddressFamily]::InterNetwork) { continue }
            $ip = $ua.Address.ToString()
            if ($ip -like '127.*' -or $ip -like '169.254.*') { continue }
            $parts = $ip.Split('.')
            $base = "$($parts[0]).$($parts[1]).$($parts[2])"
            for ($h = 1; $h -le 254; $h++) {
                $cand = "$base.$h"
                if ($cand -eq $ip) { continue }
                if ($seen.ContainsKey($cand)) { continue }
                $seen[$cand] = $true
                [void]$list.Add($cand)
            }
        }
    }
    return ,$list
}

# 并发扫本机所在 /24，返回开了 TCP 8710 的地址（通常 0 或 1 个）
function Find-CproOnLan {
    param(
        [int]$Port = 8710,
        [int]$TimeoutMs = 800,
        [scriptblock]$Log
    )
    $targets = Get-CproLanScanTargets
    if ($targets.Count -eq 0) { return @() }
    if ($Log) { & $Log ("      扫本机所在 /24 的 $($targets.Count) 个地址，找 TCP $Port（最多约 {0:N1} s）..." -f ($TimeoutMs / 1000.0)) }

    $pending = New-Object System.Collections.ArrayList
    foreach ($t in $targets) {
        $c = New-Object System.Net.Sockets.TcpClient
        try { $c.NoDelay = $true } catch { }
        try {
            $iar = $c.BeginConnect($t, $Port, $null, $null)
            [void]$pending.Add([pscustomobject]@{ Ip = $t; Client = $c; Iar = $iar })
        } catch {
            try { $c.Close() } catch { }
        }
    }

    $open = New-Object System.Collections.ArrayList
    $deadline = [DateTime]::UtcNow.AddMilliseconds($TimeoutMs)
    $firstHitAt = [DateTime]::MinValue
    while ($pending.Count -gt 0) {
        if ([DateTime]::UtcNow -ge $deadline) { break }
        # 已经命中就先再等 250 ms 收一下重复项，然后提前结束（常见情况 1.5 s 内出结果）
        if ($open.Count -gt 0 -and (([DateTime]::UtcNow - $firstHitAt).TotalMilliseconds -ge 250)) { break }
        # 注意：WaitHandle.WaitAny 一次最多 64 个句柄，254 个地址不能用它；
        # 这里用非阻塞 WaitOne(0) 轮询 + 25 ms 睡眠，单线程也够快。
        $finished = New-Object System.Collections.ArrayList
        for ($i = 0; $i -lt $pending.Count; $i++) {
            if ($pending[$i].Iar.AsyncWaitHandle.WaitOne(0, $false)) { [void]$finished.Add($i) }
        }
        for ($j = $finished.Count - 1; $j -ge 0; $j--) {
            $idx = $finished[$j]
            $p = $pending[$idx]
            $pending.RemoveAt($idx)
            try {
                $p.Client.EndConnect($p.Iar)
                if ($open.Count -eq 0) { $firstHitAt = [DateTime]::UtcNow }
                [void]$open.Add($p.Ip)
            } catch { }
            try { $p.Client.Close() } catch { }
        }
        if ($pending.Count -gt 0 -and $finished.Count -eq 0) { Start-Sleep -Milliseconds 25 }
    }
    foreach ($p in $pending) { try { $p.Client.Close() } catch { } }
    return ,$open
}

# 三级自动取址；找不到返回 $null（由调用方提示人工输入）
function Find-CproWifiIp {
    param(
        [string]$Hdc,
        [string]$Root,
        [int]$Port = 8710
    )

    # 1) 上次成功的地址（先做 TCP 预检，防止 CPRO 换过地址）
    $cached = Get-CproCachedIp -Root $Root
    if ($cached) {
        Write-Host "      上次地址 $cached ..." -NoNewline
        if (Test-CproTcpPort -Ip $cached -Port $Port -TimeoutMs 1200) {
            Write-Host " 仍在" -ForegroundColor Green
            return $cached
        }
        Write-Host " 已失效（CPRO 换址或没上电）" -ForegroundColor DarkGray
    }

    # 2) USB 在位：直接读 wlan0
    if (Test-CproUsbConnected -Hdc $Hdc) {
        $ip = Read-CproWlanIpViaUsb -Hdc $Hdc
        if ($ip) {
            Write-Host "      USB 在线，从 CPRO 读到 wlan0 = $ip" -ForegroundColor Green
            return $ip
        }
        Write-Host '      USB 在线但读不到 wlan0（WiFi 没连？），改用网段扫描。' -ForegroundColor Yellow
    }

    # 3) 本网段扫描
    $found = Find-CproOnLan -Port $Port -TimeoutMs 2500 -Log { param($m) Write-Host $m }
    if ($found.Count -gt 0) {
        if ($found.Count -gt 1) {
            Write-Host "      发现多个开放 $Port 的地址：$($found -join ', ')；取第一个。" -ForegroundColor Yellow
        }
        Write-Host "      网段扫描命中 $($found[0])" -ForegroundColor Green
        return $found[0]
    }
    return $null
}

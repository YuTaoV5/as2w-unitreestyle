# 从 CPRO 拉取户外测试日志（USB 或 WiFi 目标均可）
# -Filter 按部署名过滤会话（默认读本包 deploy.txt 第一行的部署名）；换其他部署时显式传 -Filter
[CmdletBinding()]
param(
    [string]$Target = '0123456789ABCDEF',
    [string]$Session = '',
    [string]$Filter = '',
    [switch]$List,
    [switch]$Live,
    [switch]$IncludeDryRun
)

$ErrorActionPreference = 'Stop'
$Root = $PSScriptRoot
# 默认过滤名 = deploy.txt 第一行（与 START.cmd / run_outdoor_session.ps1 同一来源），
# 这样换部署后"拉最新一场"不用手动传 -Filter。
if (-not $Filter) {
    $deployFile = Join-Path $Root 'deploy.txt'
    if (Test-Path $deployFile) {
        $line = (Get-Content $deployFile -TotalCount 1 | ForEach-Object { ([string]$_).Trim() }) | Where-Object { $_ -and -not $_.StartsWith('#') } | Select-Object -First 1
        if ($line) { $Filter = $line }
    }
    if (-not $Filter) { $Filter = 'stair20' }
}
$Hdc = Join-Path $Root 'hdc\hdc.exe'
$env:PATH = (Join-Path $Root 'hdc') + ';' + $env:PATH
if (-not (Test-Path $Hdc)) { throw "缺少 $Hdc" }

# 2026-11-28：不传 -Target 时自动找 CPRO（USB 优先 -> 记忆地址 -> 网段扫 8710），
# 不用再敲 IP；显式 -Target 时行为与以前完全一致。
if (-not $PSBoundParameters.ContainsKey('Target')) {
    . (Join-Path $Root 'cpro_find.ps1')
    if (Test-CproUsbConnected -Hdc $Hdc) {
        $Target = $script:CproUsbTarget
    } else {
        $ip = Find-CproWifiIp -Hdc $Hdc -Root $Root -Port 8710
        if (-not $ip) {
            throw '拿不到 CPRO 地址：插上 USB 数据线，或确认笔记本和 CPRO 在同一个路由器下（会自动扫 TCP 8710）。'
        }
        $Target = "$ip`:8710"
        Write-Host "目标（自动取址）：$Target" -ForegroundColor Green
    }
}

function Get-TargetLines {
    @(& $Hdc list targets -v 2>&1 | ForEach-Object { ([string]$_).Trim() } | Where-Object { $_ })
}
$lines = Get-TargetLines
if (($lines -join "`n") -notmatch [regex]::Escape($Target)) {
    if ($Target -match ':\d+$') {
        & $Hdc tconn $Target | Out-Null
        Start-Sleep -Seconds 2
        $lines = Get-TargetLines
    }
}
if (-not ($lines | Where-Object { $_ -match [regex]::Escape($Target) })) {
    throw "HDC 目标 $Target 不在线"
}

function RemoteLs([string]$pattern) {
    $cmd = "ls -1dt $pattern 2>/dev/null | head -40"
    & $Hdc -t $Target shell "/data/local/tmp/as2w_field/cpro_ubuntu.sh /bin/bash -lc '$cmd'" 2>&1 |
        ForEach-Object { ([string]$_).Trim() } | Where-Object { $_ -like '/root/field_sessions/*' }
}

if ($List) {
    Write-Host '会话目录（新到旧）：' -ForegroundColor Cyan
    RemoteLs '/root/field_sessions/*' | ForEach-Object { $_ }
    Write-Host ''
    Write-Host 'live 控制台日志：' -ForegroundColor Cyan
    RemoteLs '/root/field_sessions/live_*.log' | ForEach-Object { $_ }
    exit 0
}

if ($Live) {
    $f = RemoteLs '/root/field_sessions/live_*.log' | Select-Object -First 1
    if (-not $f) { throw 'CPRO 上没有 live_*.log' }
    $dest = Join-Path $Root 'logs'
    New-Item -ItemType Directory -Force -Path $dest | Out-Null
    $hostPath = $f -replace '^/root/', '/data/ubuntu_in_hm/ubuntu_rootfs/root/'
    Write-Host "拉取 $hostPath"
    & $Hdc -t $Target file recv $hostPath $dest
    exit $LASTEXITCODE
}

if (-not $Session) {
    # CPRO 端会话目录名把部署名的 '_' 规范化成 '-'（v66glide_factory -> v66glide-factory），
    # 所以过滤时要让 '_' 与 '-' 互相等价，否则按 deploy.txt 读出来的名字一个也匹配不上。
    $filterPattern = [regex]::Escape($Filter) -replace '[_\-]', '[-_]'
    $Session = RemoteLs '/root/field_sessions/*' |
        Where-Object { $_ -match $filterPattern } |
        Where-Object { $IncludeDryRun -or $_ -notmatch 'dry-run' } |
        Select-Object -First 1
}
if (-not $Session) { throw "没有可拉取的、匹配 -Filter $Filter 的会话（列全部用 -List；含 dry-run 加 -IncludeDryRun）" }

$dir = if ($Session.StartsWith('/root/')) { $Session } else { "/root/field_sessions/$Session" }
$sessionName = Split-Path -Leaf $dir
$hostPath = $dir -replace '^/root/', '/data/ubuntu_in_hm/ubuntu_rootfs/root/'
$dest = Join-Path $Root 'logs\field_sessions'
$localSession = Join-Path $dest $sessionName
New-Item -ItemType Directory -Force -Path $localSession | Out-Null
Write-Host "拉取 $hostPath"
# 2026-11-30 规则：完整六件套逐文件回传 + 立即打包。
$sixFiles = @('session.log', 'publisher.log', 'debug_policy.csv',
              'debug_lowcmd.csv', 'low_capture_fast.log', 'low_protection.log',
              'policy_diag.log')
$got = 0
foreach ($f in $sixFiles) {
    & $Hdc -t $Target file recv "$hostPath/$f" $localSession 2>&1 | Out-Null
    $localFile = Join-Path $localSession $f
    if ((Test-Path -LiteralPath $localFile) -and ((Get-Item -LiteralPath $localFile).Length -gt 0)) {
        $got++
        Write-Host ("  OK  {0} ({1:N1} MB)" -f $f, ((Get-Item -LiteralPath $localFile).Length / 1MB)) -ForegroundColor DarkGray
    } elseif ($f -ne 'policy_diag.log') {
        Write-Host "  MISS $f" -ForegroundColor Yellow
    }
}
Write-Host "本地会话：$localSession（$got 个文件）" -ForegroundColor Green
$pack = Join-Path $Root '打包日志.ps1'
if (Test-Path -LiteralPath $pack) { & $pack -Session $sessionName }
exit 0

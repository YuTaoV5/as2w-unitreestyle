# 打包一场测试日志（六件套 + 笔记本控制台 + MANIFEST）
#
# 规则（2026-11-30 操作员要求）：今后每场测试结束都要把 CPRO 的完整六件套
# 回传并打包。六件套 = session.log / publisher.log / debug_policy.csv /
# debug_lowcmd.csv / low_capture_fast.log / low_protection.log。
#
# 用法：
#   .\打包日志.ps1 -Session 20261130-111748_v66glideland-flatstep-factory
#   .\打包日志.ps1 -All                 # logs\field_sessions 下全部场次
#   .\打包日志.ps1 -All -IncludeDryRun  # 含 dry-run（dry-run 没有 lowcmd/lowstate）
#
# 只读：只读 logs\field_sessions 与 logs\*.log，写 logs\packages\<场次>.zip。
[CmdletBinding()]
param(
    [string]$Session = '',
    [switch]$All,
    [switch]$IncludeDryRun,
    [string]$OutDir = '',
    [string]$ConsoleLog = ''
)

$ErrorActionPreference = 'Stop'
$Root = $PSScriptRoot
$LogRoot = Join-Path $Root 'logs'
$FieldRoot = Join-Path $LogRoot 'field_sessions'
if (-not (Test-Path $FieldRoot)) { throw "缺少 $FieldRoot（本包还没拉过会话）" }
if (-not $OutDir) { $OutDir = Join-Path $LogRoot 'packages' }
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null
Add-Type -AssemblyName System.IO.Compression.FileSystem | Out-Null

$Six = @('session.log', 'publisher.log', 'debug_policy.csv',
         'debug_lowcmd.csv', 'low_capture_fast.log', 'low_protection.log')

function Find-ConsoleLog([string]$name) {
    if ($ConsoleLog) {
        return (Resolve-Path -LiteralPath $ConsoleLog -ErrorAction SilentlyContinue)
    }
    # 会话名与控制台文件名的时间戳通常差 1 s（会话先建目录、控制台后开文件），
    # 所以按“最接近会话开始时间、且相差 <=120 s”匹配，而不是硬套同一前缀。
    if ($name -notmatch '^(\d{8}-\d{6})') { return $null }
    $sessionAt = [datetime]::ParseExact($Matches[1], 'yyyyMMdd-HHmmss', $null)
    $best = $null; $bestDelta = 1e9
    foreach ($f in (Get-ChildItem -LiteralPath $LogRoot -File -Filter '*_laptop_console.log')) {
        if ($f.Name -notmatch '^(\d{8}-\d{6})') { continue }
        $at = [datetime]::ParseExact($Matches[1], 'yyyyMMdd-HHmmss', $null)
        $delta = [math]::Abs(($at - $sessionAt).TotalSeconds)
        if ($delta -le 120 -and $delta -lt $bestDelta) { $best = $f.FullName; $bestDelta = $delta }
    }
    return $best
}

function Write-Manifest([string]$path, [string]$name, [bool]$dryRun,
                        $present, $missing, $console) {
    $lines = New-Object System.Collections.Generic.List[string]
    $lines.Add("session=$name")
    $lines.Add("packaged_at=$((Get-Date).ToString('s'))")
    $lines.Add("mode=$(if ($dryRun) { 'DRY_RUN' } else { 'MOTION' })")
    $lines.Add("six_piece_present=$($present.Count)/6")
    $lines.Add("six_piece_missing=$($missing -join ',')")
    $lines.Add('')
    $lines.Add('file,bytes,sha256')
    foreach ($f in $present) {
        $item = Get-Item -LiteralPath $f
        $h = (Get-FileHash -LiteralPath $f -Algorithm SHA256).Hash.ToLower()
        $lines.Add("$([IO.Path]::GetFileName($f)),$($item.Length),$h")
    }
    if ($console) {
        $item = Get-Item -LiteralPath $console
        $h = (Get-FileHash -LiteralPath $console -Algorithm SHA256).Hash.ToLower()
        $lines.Add("$([IO.Path]::GetFileName($console)),$($item.Length),$h")
    }
    [System.IO.File]::WriteAllText($path, ($lines -join "`n") + "`n",
                                   [System.Text.UTF8Encoding]::new($false))
}

function Package-One([string]$dir) {
    $name = Split-Path -Leaf $dir
    $dryRun = $name -match 'dry-run'
    if ($dryRun -and -not $IncludeDryRun -and -not $Session) {
        Write-Host "  跳过 dry-run：$name（加 -IncludeDryRun 才打包）" -ForegroundColor DarkGray
        return $null
    }

    $present = @()
    $missing = @()
    foreach ($f in $Six) {
        $p = Join-Path $dir $f
        if ((Test-Path -LiteralPath $p) -and ((Get-Item -LiteralPath $p).Length -gt 0)) {
            $present += $p
        } else {
            $missing += $f
        }
    }
    $console = Find-ConsoleLog $name

    $zipPath = Join-Path $OutDir "$name.zip"
    $tmpManifest = Join-Path $env:TEMP "manifest_$name.txt"
    Write-Manifest $tmpManifest $name $dryRun $present $missing $console

    if (Test-Path -LiteralPath $zipPath) { Remove-Item -LiteralPath $zipPath -Force }
    $zip = [System.IO.Compression.ZipFile]::Open($zipPath, 'Create')
    try {
        [System.IO.Compression.ZipFileExtensions]::CreateEntryFromFile(
            $zip, $tmpManifest, 'MANIFEST.txt', 'Optimal') | Out-Null
        foreach ($f in $present) {
            $entry = Split-Path -Leaf $f
            [System.IO.Compression.ZipFileExtensions]::CreateEntryFromFile(
                $zip, $f, $entry, 'Optimal') | Out-Null
        }
        if ($console) {
            [System.IO.Compression.ZipFileExtensions]::CreateEntryFromFile(
                $zip, $console, (Split-Path -Leaf $console), 'Optimal') | Out-Null
        }
    } finally {
        $zip.Dispose()
        Remove-Item -LiteralPath $tmpManifest -Force -ErrorAction SilentlyContinue
    }

    $size = (Get-Item -LiteralPath $zipPath).Length
    $tag = if ($dryRun) { 'DRY-RUN' } else { 'MOTION' }
    Write-Host ("  [{0}] {1} -> {2} ({3:N1} MB, six={4}/6{5})" -f
        $tag, $name, $zipPath, ($size / 1MB), $present.Count,
        $(if ($missing.Count) { ', missing=' + ($missing -join ',') } else { '' })) `
        -ForegroundColor $(if ($present.Count -eq 6 -or $dryRun) { 'Green' } else { 'Yellow' })
    return [pscustomobject]@{
        Session = $name; Zip = $zipPath; Size = $size
        Present = $present.Count; Missing = $missing; DryRun = $dryRun
    }
}

Write-Host '=== 打包测试日志（六件套 + 控制台 + MANIFEST） ===' -ForegroundColor Cyan
$results = @()
if ($Session) {
    $dir = if (Test-Path -LiteralPath $Session) { $Session } else { Join-Path $FieldRoot $Session }
    if (-not (Test-Path -LiteralPath $dir)) { throw "找不到会话目录：$dir" }
    $results += Package-One $dir
} elseif ($All) {
    Get-ChildItem -LiteralPath $FieldRoot -Directory | Sort-Object LastWriteTime |
        ForEach-Object { $results += Package-One $_.FullName }
} else {
    $latest = Get-ChildItem -LiteralPath $FieldRoot -Directory |
        Where-Object { $IncludeDryRun -or $_.Name -notmatch 'dry-run' } |
        Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if (-not $latest) { throw '没有可打包的会话（加 -IncludeDryRun 可打包 dry-run）' }
    $results += Package-One $latest.FullName
}

$ok = @($results | Where-Object { $_ }).Count
Write-Host "完成：$ok 个 ZIP，目录 $OutDir" -ForegroundColor Green
$bad = @($results | Where-Object { $_ -and -not $_.DryRun -and $_.Present -lt 6 })
if ($bad.Count) {
    Write-Warning ("以下运动会话六件套不完整：" + (($bad | ForEach-Object { $_.Session }) -join ', '))
    exit 2
}
exit 0

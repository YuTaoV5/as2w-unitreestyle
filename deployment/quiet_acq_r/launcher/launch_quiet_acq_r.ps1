# quiet_acq_r 一键启动器（本机 Windows -> CPRO，HDC/USB）

#

# 默认：只做预检（离线审计 + DDS/状态只读检查），不下发任何 LowCmd。

# -Go：运动会话（A 起身 / B 接管 / 摇杆控制 / Y 趴下 / X 急停）。

#

# 独立部署：CPRO 上 /root/quiet_acq_r_20261214 + build-quiet_acq_r，

# 不修改 /root/as2w_deploy 与 fsall16_kd1 的任何编译/运行文件。

[CmdletBinding()]

param(

    [switch]$Go,

    [switch]$ConfirmMotion,

    [switch]$Yes,

    [int]$MonitorSeconds = 900,

    [string]$Target = '0123456789ABCDEF',

    [switch]$Rebuild,

    [switch]$SkipNetApply

)



$ErrorActionPreference = 'Stop'

$Root = $PSScriptRoot

$Hdc = Join-Path $Root 'hdc\hdc.exe'

$RemoteRoot = '/root/quiet_acq_r_20261214'

$HostRoot = '/data/ubuntu_in_hm/ubuntu_rootfs/root/quiet_acq_r_20261214'

$Session = "$RemoteRoot/tools/run_quiet_acq_r_field_session.sh"

$Bin = "$RemoteRoot/build-quiet_acq_r/deploy/robots/as2w/quiet_acq_r/as2w_quiet_acq_r_publish"

$Ubuntu = '/data/local/tmp/as2w_field/cpro_ubuntu.sh'



function Fail([string]$m) {

    Write-Host ''

    Write-Host "FATAL: $m" -ForegroundColor Red

    exit 1

}



if (-not (Test-Path -LiteralPath $Hdc)) { Fail "缺少 hdc：$Hdc（把 hdc.exe + libusb_shared.dll 放在 launcher\hdc\）" }



Write-Host '=== quiet_acq_r 一键启动（独立部署，不碰 fsall16_kd1） ===' -ForegroundColor Cyan

$targets = @(& $Hdc list targets -v 2>&1 | ForEach-Object { [string]$_ })

if (($targets -join "`n") -notmatch [regex]::Escape($Target)) {

    Fail "HDC 目标 $Target 不在线。检查 USB、CPRO 上电；必要时手动 hdc kill -r / start -r 后再试。"

}

if (($targets -join "`n") -notmatch "$([regex]::Escape($Target)).*Connected") {

    Fail "HDC 目标 $Target 存在但未 Connected。"

}

Write-Host "目标 $Target USB Connected" -ForegroundColor Green



# ---------- 0. CPRO 主机侧机器人子网（幂等，只改 CPRO 网络，不碰机器人） ----------

if (-not $SkipNetApply) {

    $nic = 'eth0'
    foreach ($cand in @('eth0','eth1')) {
        $c = ((& $Hdc shell "cat /sys/class/net/$cand/carrier 2>/dev/null" 2>&1) -join '').Trim()
        if ($c -eq '1') { $nic = $cand; break }
    }
    Write-Host "网络预检：$nic 机器人子网（cpro_host_net.sh apply）..." -ForegroundColor DarkGray

    $net = @(& $Hdc shell "AS2W_ROBOT_NIC=$nic sh /data/local/tmp/as2w_field/cpro_host_net.sh apply" 2>&1 | ForEach-Object { [string]$_ })

    $net | Where-Object { $_ -match '^(eth0|eth1|PING|[0-9]+ packets|rtt|---)' } | ForEach-Object { Write-Host "  $_" -ForegroundColor DarkGray }

    if (($net -join "`n") -match '100% packet loss') {

        Write-Host '  WARNING: 机器人主控 ping 不通（可能机器人没上电，或网线没插在 eth0）。' -ForegroundColor Yellow

    }

}



function Invoke-Ubuntu([string]$inner, [switch]$Stream) {

    $remote = "$Ubuntu /bin/bash -lc '$inner'"

    if ($Stream) {

        & $Hdc shell $remote 2>&1 | ForEach-Object { $line = [string]$_; Write-Host $line; $line }

    } else {

        @(& $Hdc shell $remote 2>&1 | ForEach-Object { [string]$_ })

    }

}



# ---------- 1. 同步会话脚本（永远用最新） ----------

$localSession = Join-Path $Root 'remote\run_quiet_acq_r_field_session.sh'

if (Test-Path -LiteralPath $localSession) {

    & $Hdc shell "mkdir -p $HostRoot/tools; echo OK" 2>&1 | Out-Null

    & $Hdc file send $localSession "$HostRoot/tools/run_quiet_acq_r_field_session.sh" 2>&1 | Out-Null

    & $Hdc shell "chmod +x $HostRoot/tools/run_quiet_acq_r_field_session.sh; echo OK" 2>&1 | Out-Null

    Write-Host '已同步会话脚本到 CPRO' -ForegroundColor DarkGray

}



# ---------- 2. 二进制检查（必要时传树 + 独立构建） ----------

$binOk = @(& $Hdc shell "test -x $HostRoot/build-quiet_acq_r/deploy/robots/as2w/quiet_acq_r/as2w_quiet_acq_r_publish && echo BIN_OK || echo BIN_MISSING" 2>&1 | ForEach-Object { [string]$_ })

if (($binOk -join ' ') -notmatch 'BIN_OK' -or $Rebuild) {

    Write-Host 'CPRO 上没有二进制或要求重建：传部署树并在独立 build 目录构建（约 1-2 分钟）...' -ForegroundColor Yellow

    $tar = Join-Path $Root 'remote\quiet_r_tree.tar.gz'

    if (-not (Test-Path -LiteralPath $tar)) { Fail "缺少 $tar" }

    & $Hdc file send $tar "$HostRoot.tree.tar.gz" 2>&1 | Out-Null

    $build = "rm -rf $RemoteRoot && mkdir -p $RemoteRoot && tar -xzf $RemoteRoot.tree.tar.gz -C $RemoteRoot && " +

             "mkdir -p $RemoteRoot/tools && cd $RemoteRoot && " +

             "cmake -S . -B build-quiet_acq_r -DCMAKE_BUILD_TYPE=Release -DAS2W_QUIET_ACQ_R=ON " +

             "-DONNXRUNTIME_ROOT=/root/ort122 -DCMAKE_PREFIX_PATH=/root/unitree_sdk2_install > build-configure.log 2>&1 && " +

             "cmake --build build-quiet_acq_r --parallel `$(nproc) > build.log 2>&1 && echo BUILD_OK"

    $out = Invoke-Ubuntu $build -Stream

    if (($out -join "`n") -notmatch 'BUILD_OK') { Fail "CPRO 构建失败（看 $RemoteRoot/build.log）" }

    # 重建后把会话脚本再发一次（rm -rf 会删掉 tools）

    if (Test-Path -LiteralPath $localSession) {

        & $Hdc shell "mkdir -p $HostRoot/tools; echo OK" 2>&1 | Out-Null

        & $Hdc file send $localSession "$HostRoot/tools/run_quiet_acq_r_field_session.sh" 2>&1 | Out-Null

        & $Hdc shell "chmod +x $HostRoot/tools/run_quiet_acq_r_field_session.sh; echo OK" 2>&1 | Out-Null

    }

}

Write-Host '二进制就绪' -ForegroundColor Green



# ---------- 3. 运动前必须显式确认 ----------

$motion = $Go -or $ConfirmMotion

if ($motion -and -not $ConfirmMotion) {

    Fail "运动会话必须同时加 -ConfirmMotion。只做预检请直接双击（不带 -go）。"

}

if ($motion) {

    Write-Host ''

    Write-Host '即将启动的是【运动会话】，将执行：' -ForegroundColor Yellow

    Write-Host '  1) ReleaseMode（释放原厂运控，机器人必须已趴下 ai_damping）'

    Write-Host '  2) publisher 唤醒 16 轴 -> Passive ready'

    Write-Host '  3) 你用原厂遥控器：A 起身 -> B 接管 -> LY/LX/RX 行走；Y 趴下；X 急停'

    Write-Host '  包线 0.8/0.45/0.8；stand-hold 120 s、walk 180 s 自动收尾'

    Write-Host '  停止运动只能靠 遥控器 X / 物理急停；Ctrl+C 不是运动急停' -ForegroundColor Red

    if (-not $Yes) {

        $ans = (Read-Host '确认现场已清空 ≥2 m、机器人已趴下、手握急停，输入 GO 继续').Trim()

        if ($ans -ne 'GO') { Write-Host '已取消。' -ForegroundColor Yellow; exit 2 }

    }

} else {

    Write-Host '预检模式：只跑离线审计 + DDS/状态只读检查，不释放运控、不发 LowCmd。' -ForegroundColor Cyan

}



# ---------- 4. 运行会话 ----------

$mode = if ($motion) { 'quiet_acq_r' } else { 'quiet_acq_r-dry-run' }

# --confirm-motion is the operator consent already given at the prompt above;

# the session feeds the publisher's own stdin 'GO' gate with it.

$extra = if ($motion) { ' --confirm-motion' } else { '' }

$mon = if ($motion) { $MonitorSeconds } else { 20 }

# hdc does not reliably propagate the remote exit code: ask the remote shell

# to print it explicitly and parse that.

$inner = "bash $Session $mode $mon$extra; echo QUIET_RC=`$?"

Write-Host ''

$output = Invoke-Ubuntu $inner -Stream

$text = ($output -join "`n")

$rcMatch = [regex]::Match($text, 'QUIET_RC=(-?\d+)')

$rc = if ($rcMatch.Success) { [int]$rcMatch.Groups[1].Value } else { $LASTEXITCODE }

$dirMatch = [regex]::Match($text, 'dir=(/root/field_sessions/\S+)')

$sessionDir = if ($dirMatch.Success) { $dirMatch.Groups[1].Value } else { '' }



# ---------- 5. 回拉日志 ----------

if ($sessionDir) {

    $name = Split-Path -Leaf $sessionDir

    $localDir = Join-Path $Root "logs\field_sessions\$name"

    New-Item -ItemType Directory -Force -Path $localDir | Out-Null

    $hostDir = $sessionDir -replace '^/root/', '/data/ubuntu_in_hm/ubuntu_rootfs/root/'

    foreach ($f in @('session.log','publisher.log','low_capture_fast.log','low_protection.log','debug_policy.csv','debug_lowcmd.csv')) {

        & $Hdc file recv "$hostDir/$f" $localDir 2>&1 | Out-Null

    }

    Write-Host ''

    Write-Host "日志已回拉：$localDir" -ForegroundColor Green

}



Write-Host ''

if ($rc -eq 0) {

    Write-Host "完成：rc=0（$mode）" -ForegroundColor Green

} else {

    Write-Host "会话退出码 rc=$rc（$mode）。看上面的 FATAL/step 行。" -ForegroundColor Yellow

    Write-Host '常见：step2 LowState 无包 = 狗没上电或 eth0 到主控没通；step3 未趴下 = 先用原厂遥控器趴下。'

}

exit $rc


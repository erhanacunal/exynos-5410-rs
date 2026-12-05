#Requires -Version 5.1
<#
.SYNOPSIS
    Build, package and send the workspace's applications (Windows counterpart of the Makefile).

.DESCRIPTION
    Targets, run from anywhere (the script works from its own directory):

      build    cargo build --release -p <app>: the application alone, with its own features
               of exynos_5410_rs (a build of the whole workspace unites them: `heap` and
               `user` link `alloc` into applications that have no allocator)
      bin      build, then <app>.bin with rust-objcopy
      img      bin, then <app>.img, an Android boot image laid out as the stock BOOT.img
      tar      img, then <app>.tar.md5 for Odin's AP slot (boot.img inside)
      flash    img, then heimdall flash --BOOT <app>.img (phone in download mode)
      send     bin, then tools/uartboot.py to uart_boot over the UART: runs it from RAM;
               with -Http, tools/httpboot.py over WiFi instead
      disasm   build, then the entry code and vector table (llvm-nm / llvm-objdump)
      clean    cargo clean

.PARAMETER Target
    One of the targets above. Default: bin.

.PARAMETER App
    The application (a workspace member). Default: hello_world.

.PARAMETER Port
    'send': the serial port (e.g. COM5). Default: $env:EXYNOS_PORT.

.PARAMETER Http
    'send': the phone's address or name, to send over WiFi (HTTP) instead of the UART. Default:
    $env:EXYNOS_HOST; give -Http uart to force the UART when that is set.

.PARAMETER Wait
    'send': seconds to wait for uart_boot (restart the phone meanwhile). Default: 0.

.PARAMETER Monitor
    'send': after sending, print the phone's output and send it the keys typed,
    one at a time (Enter as CR), until Ctrl-C or Ctrl-]. With -Http, needs -Port too.

.EXAMPLE
    .\make.ps1 img -App uart_boot
    .\make.ps1 flash -App uart_boot
    .\make.ps1 send -App cpu_test -Port COM5 -Monitor
    .\make.ps1 send -App smp_test -Port COM5 -Wait 30 -Monitor
    .\make.ps1 send -App wifi_test -Http 192.168.88.160 -Port COM8 -Monitor
#>
param(
    [Parameter(Position = 0)]
    [ValidateSet('build', 'bin', 'img', 'tar', 'flash', 'send', 'disasm', 'clean')]
    [string] $Target = 'bin',
    [string] $App = 'hello_world',
    [string] $Port = $env:EXYNOS_PORT,
    [string] $Http = $env:EXYNOS_HOST,
    [int] $Wait = 0,
    [switch] $Monitor
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$Root = $PSScriptRoot
$Out  = Join-Path $Root 'target\armv7a-none-eabihf\release'
$Elf  = Join-Path $Out $App
$Bin  = Join-Path $Out "$App.bin"
$Img  = Join-Path $Out "$App.img"
$Tar  = Join-Path $Out "$App.tar.md5"
# The BOOT partition: 8 MiB (the stock BOOT.img dump), one 2048-byte header page first.
$MaxSize = 8MB - 2048

function Fail([string] $Text) { Write-Host "error: $Text" -ForegroundColor Red; exit 1 }

function Invoke-Checked([string] $Exe, [string[]] $Arguments) {
    & $Exe @Arguments
    if ($LASTEXITCODE -ne 0) { Fail "$([IO.Path]::GetFileName($Exe)) failed ($LASTEXITCODE)" }
}

# The toolchain's own LLVM tools (rustup component add llvm-tools).
function Get-Tool([string] $Name) {
    $sysroot = (& rustc --print sysroot).Trim()
    $hostLine = (& rustc -vV) | Where-Object { $_ -like 'host: *' }
    $hostTriple = $hostLine.Substring(6).Trim()
    $path = Join-Path $sysroot "lib\rustlib\$hostTriple\bin\$Name.exe"
    if (Test-Path $path) { return $path }
    $onPath = Get-Command $Name -ErrorAction SilentlyContinue
    if ($onPath) { return $onPath.Source }
    Fail "$Name not found. Run: rustup component add llvm-tools"
}

# `python3` on Windows is often the Store stub; prefer python, then the py launcher.
function Get-Python {
    foreach ($candidate in 'python', 'py') {
        $cmd = Get-Command $candidate -ErrorAction SilentlyContinue
        if ($cmd -and $cmd.Source -notlike '*WindowsApps*') {
            if ($candidate -eq 'py') { return @($cmd.Source, '-3') }
            return @($cmd.Source)
        }
    }
    Fail 'Python 3 not found on PATH.'
}

function Invoke-Python([string[]] $Arguments) {
    $py = @(Get-Python)
    $all = @($py | Select-Object -Skip 1) + $Arguments
    Invoke-Checked $py[0] $all
}

function Step-Build {
    Push-Location $Root
    try { Invoke-Checked 'cargo' @('build', '--release', '-p', $App) }
    finally { Pop-Location }
    if (-not (Test-Path $Elf)) { Fail "no ELF for '$App': $Elf (is it a workspace member?)" }
}

function Step-Bin {
    Step-Build
    Invoke-Checked (Get-Tool 'rust-objcopy') @('-O', 'binary', $Elf, $Bin)
    $size = (Get-Item $Bin).Length
    Write-Host "${Bin}: $size bytes"
    if ($size -gt $MaxSize) { Fail 'larger than the BOOT partition' }
}

function Step-Img {
    Step-Bin
    Invoke-Python @((Join-Path $Root 'tools\mkbootimg.py'), '--kernel', $Bin, '-o', $Img)
}

function Step-Tar {
    Step-Img
    # Odin wants the member named after the partition's file.
    $staging = Join-Path $Out 'odin'
    New-Item -ItemType Directory -Force $staging | Out-Null
    $boot = Join-Path $staging 'boot.img'
    Copy-Item $Img $boot -Force
    Invoke-Python @((Join-Path $Root 'tools\odintar.py'), '-o', $Tar, $boot)
}

function Step-Flash {
    Step-Img
    $heimdall = Get-Command 'heimdall' -ErrorAction SilentlyContinue
    if (-not $heimdall) { Fail "heimdall not found on PATH; or use '.\make.ps1 tar' and Odin's AP slot" }
    Write-Host 'Phone in download mode (volume down + home + power, then volume up)?'
    Invoke-Checked $heimdall.Source @('flash', '--BOOT', $Img)
}

function Step-Send {
    Step-Bin
    if ($Http -and $Http -ne 'uart') {
        $httpArgs = @((Join-Path $Root 'tools\httpboot.py'), '--host', $Http)
        if ($Wait -gt 0) { $httpArgs += @('--wait', "$Wait") }
        $httpArgs += $Bin
        Invoke-Python $httpArgs
        if ($Monitor) {
            if (-not $Port) { Fail '-Monitor with -Http needs the serial port: -Port COM5' }
            Invoke-Python @((Join-Path $Root 'tools\uartboot.py'), '--port', $Port, '--monitor')
        }
        return
    }
    if (-not $Port) { Fail 'give the serial port: -Port COM5 (or set $env:EXYNOS_PORT)' }
    $toolArgs = @((Join-Path $Root 'tools\uartboot.py'), '--port', $Port)
    if ($Wait -gt 0) { $toolArgs += @('--wait', "$Wait") }
    if ($Monitor) { $toolArgs += '--monitor' }
    $toolArgs += $Bin
    Invoke-Python $toolArgs
}

function Show-Section([string[]] $Lines, [string] $StartPattern) {
    $on = $false
    foreach ($line in $Lines) {
        if (-not $on -and $line -cmatch $StartPattern) { $on = $true }
        if ($on) { $line }
    }
}

function Step-Disasm {
    Step-Build
    $nm = Get-Tool 'llvm-nm'
    $objdump = Get-Tool 'llvm-objdump'
    $dis = @('-d', '--no-show-raw-insn', '--mattr=+virtualization')

    & $nm $Elf | Where-Object { $_ -cmatch ' (_start|__exynos_vectors|__image_end|__bss_start|__stacks_end)$' }

    Write-Host ''; Write-Host '--- _start: zImage header, the data words at 0x24-0x33 are not code'
    Show-Section (& $objdump @dis '--disassemble-symbols=_start' $Elf) '<_start>:'

    Write-Host ''; Write-Host '--- entry code up to main'
    & $objdump @dis '--disassemble-symbols=__exynos_boot,__exynos_relocated' $Elf |
        Where-Object { $_ -cmatch '^[0-9a-f]+( <|:)' }

    Write-Host ''; Write-Host '--- vector table'
    Show-Section (& $objdump @dis '--disassemble-symbols=__exynos_vectors' $Elf) '<__exynos_vectors>:'
}

if (-not (Get-Command cargo -ErrorAction SilentlyContinue)) { Fail 'cargo not found. Install Rust via rustup.' }

switch ($Target) {
    'build'  { Step-Build }
    'bin'    { Step-Bin }
    'img'    { Step-Img }
    'tar'    { Step-Tar }
    'flash'  { Step-Flash }
    'send'   { Step-Send }
    'disasm' { Step-Disasm }
    'clean'  { Push-Location $Root; try { Invoke-Checked 'cargo' @('clean') } finally { Pop-Location } }
}

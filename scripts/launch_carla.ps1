# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
# Start the separate CARLA installation with the Phase 1 low-resource defaults.
[CmdletBinding()]
param(
    [string]$Simulator = 'C:\Simulators\CARLA_0.9.16\CarlaUE4.exe',
    [ValidateRange(1, 65535)][int]$Port = 2000
)

$ErrorActionPreference = 'Stop'
if (-not (Test-Path -LiteralPath $Simulator -PathType Leaf)) {
    throw "CARLA executable not found at $Simulator"
}
if (Get-Process -Name 'CarlaUE4*' -ErrorAction SilentlyContinue) {
    throw 'A CARLA process is already running. Reuse it for Phase 1.'
}
$exe = Get-Item -LiteralPath $Simulator
Start-Process -FilePath $exe.FullName -WorkingDirectory $exe.DirectoryName -ArgumentList @(
    '-quality-level=Low', '-windowed', '-ResX=800', '-ResY=600', "-carla-rpc-port=$Port"
)

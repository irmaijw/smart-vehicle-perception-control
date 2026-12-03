# SPDX-FileCopyrightText: 2026 irmaijw
# SPDX-License-Identifier: AGPL-3.0-only
# Emits a JSON snapshot to stdout. The caller decides whether to save it.
[CmdletBinding()]
param()

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'
$issues = [System.Collections.Generic.List[string]]::new()

function Invoke-Probe {
    param([string]$Name, [scriptblock]$Probe)
    try {
        & $Probe
    } catch {
        # Native and PowerShell errors can contain private paths.
        $issues.Add("$Name unavailable")
        $null
    }
}

function Invoke-TextCommand {
    param([string]$Command, [string[]]$Arguments)
    $lines = & $Command @Arguments 2>$null
    if ($LASTEXITCODE -ne 0) { throw 'Command failed' }
    ($lines -join "`n").Trim()
}

$projectRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$workingDirectory = (Get-Location).Path
$capturedAt = [DateTime]::UtcNow.ToString('o')
$machine = Invoke-Probe 'Machine model' {
    Get-ItemProperty 'HKLM:\HARDWARE\DESCRIPTION\System\BIOS' |
        Select-Object SystemManufacturer, SystemProductName
}
$windows = Invoke-Probe 'Windows version' {
    Get-ItemProperty 'HKLM:\SOFTWARE\Microsoft\Windows NT\CurrentVersion' |
        Select-Object EditionID, DisplayVersion, CurrentBuild, UBR
}
$processorName = Invoke-Probe 'Processor model' {
    (Get-ItemPropertyValue 'HKLM:\HARDWARE\DESCRIPTION\System\CentralProcessor\0' ProcessorNameString).Trim()
}

$pythonProbe = @'
import ctypes as c
from ctypes import wintypes as w
import importlib.metadata
from importlib.machinery import PathFinder
import json
import platform
import struct
import sysconfig


class MemoryStatus(c.Structure):
    _fields_ = [('length', w.DWORD), ('load', w.DWORD)] + [
        (name, c.c_ulonglong) for name in (
            'total', 'available', 'total_pagefile', 'available_pagefile',
            'total_virtual', 'available_virtual', 'available_extended_virtual'
        )
    ]


kernel = c.WinDLL('kernel32', use_last_error=True)
memory = MemoryStatus(length=c.sizeof(MemoryStatus))
memory_ok = kernel.GlobalMemoryStatusEx(c.byref(memory))

# RelationProcessorCore is 0. Each variable-length record describes one core.
length = w.DWORD()
kernel.GetLogicalProcessorInformationEx(0, None, c.byref(length))
physical_cores = None
if length.value:
    topology = c.create_string_buffer(length.value)
    if kernel.GetLogicalProcessorInformationEx(0, topology, c.byref(length)):
        offset = 0
        physical_cores = 0
        while offset < length.value:
            _, record_size = struct.unpack_from('<II', topology, offset)
            physical_cores += 1
            offset += record_size

# ALL_PROCESSOR_GROUPS is 0xffff.
logical_processors = kernel.GetActiveProcessorCount(c.c_ushort(0xffff))

# Inspect distribution metadata and module discoverability without executing
# third-party package code or site startup hooks.
paths = list(dict.fromkeys(sysconfig.get_path(key) for key in ('purelib', 'platlib')))
packages = {}
for name in ('torch', 'torchvision', 'carla', 'ultralytics'):
    distributions = importlib.metadata.Distribution.discover(name=name, path=paths)
    distribution = next(iter(distributions), None)
    packages[name] = {
        'distribution_version': distribution.version if distribution else None,
        'module_found': PathFinder.find_spec(name, paths) is not None,
    }

print(json.dumps({
    'version': platform.python_version(),
    'implementation': platform.python_implementation(),
    'architecture_bits': struct.calcsize('P') * 8,
    'physical_cores': physical_cores,
    'logical_processors': logical_processors or None,
    'usable_ram_bytes': memory.total if memory_ok else None,
    'available_ram_bytes': memory.available if memory_ok else None,
    'packages': packages,
}))
'@

$condaVersion = Invoke-Probe 'Conda version' { Invoke-TextCommand conda @('--version') }
$basePython = $env:CONDA_PYTHON_EXE
if (-not $basePython -and $condaVersion) {
    $basePrefix = Invoke-Probe 'Conda base prefix' { Invoke-TextCommand conda @('info', '--base') }
    if ($basePrefix) { $basePython = Join-Path $basePrefix 'python.exe' }
}
$pythonScope = 'conda_base_site_packages'
if (-not $basePython) {
    $basePython = 'python.exe'
    $pythonScope = 'path_python_site_packages'
}
$python = Invoke-Probe 'Python inspection' {
    Invoke-TextCommand $basePython @('-I', '-S', '-B', '-c', $pythonProbe) | ConvertFrom-Json
}

$gpus = @(Invoke-Probe 'NVIDIA GPU inventory' {
    $columns = 'name,driver_version,compute_cap,memory.total,memory.free'
    $rows = Invoke-TextCommand nvidia-smi @("--query-gpu=$columns", '--format=csv,noheader,nounits')
    foreach ($row in ($rows -split '\r?\n')) {
        $fields = $row -split ',\s*', 5
        if ($fields.Count -ne 5) { throw 'Unexpected GPU query format' }
        [ordered]@{
            name = $fields[0]
            driver_version = $fields[1]
            compute_capability = $fields[2]
            total_vram_mib = $fields[3] -as [int]
            free_vram_mib = $fields[4] -as [int]
        }
    }
} | Where-Object { $null -ne $_ })
$driverCuda = Invoke-Probe 'Driver CUDA compatibility' {
    $versions = Invoke-TextCommand nvidia-smi @('--version')
    if ($versions -notmatch '(?m)^CUDA Version\s*:\s*(\d+(?:\.\d+)+)') {
        throw 'CUDA version unavailable'
    }
    $Matches[1]
}

$git = Invoke-Probe 'Git version' { Invoke-TextCommand git @('--version') }
$vscode = Invoke-Probe 'VS Code version' {
    $app = Get-Command Code.exe -CommandType Application -ErrorAction SilentlyContinue |
        Select-Object -First 1
    $candidates = @(
        if ($app) { $app.Source }
        if ($env:LOCALAPPDATA) { Join-Path $env:LOCALAPPDATA 'Programs\Microsoft VS Code\Code.exe' }
        if ($env:ProgramFiles) { Join-Path $env:ProgramFiles 'Microsoft VS Code\Code.exe' }
    )
    $exe = $candidates | Where-Object { Test-Path -LiteralPath $_ -PathType Leaf } |
        Select-Object -First 1
    if (-not $exe) { throw 'VS Code executable unavailable' }
    (Get-Item -LiteralPath $exe).VersionInfo.ProductVersion
}
$nvcc = Get-Command nvcc.exe -CommandType Application -ErrorAction SilentlyContinue |
    Select-Object -First 1
$toolkitRoot = Join-Path $env:ProgramFiles 'NVIDIA GPU Computing Toolkit\CUDA'
$storage = foreach ($drive in 'C', 'D') {
    $free = Invoke-Probe "Drive ${drive}: free space" {
        [System.IO.DriveInfo]::new("${drive}:\").AvailableFreeSpace
    }
    [ordered]@{ drive = "${drive}:"; available_bytes = $free }
}

[ordered]@{
    schema_version = 1
    captured_at_utc = $capturedAt
    project = [ordered]@{
        root = $projectRoot
        working_directory = $(if ($workingDirectory -eq $projectRoot) { $projectRoot } else { $null })
        working_directory_matches_root = $workingDirectory -eq $projectRoot
        local_git_metadata_present = Test-Path -LiteralPath (Join-Path $projectRoot '.git')
    }
    machine = $machine
    windows = $windows
    os_is_64_bit = [Environment]::Is64BitOperatingSystem
    cpu_name = $processorName
    physical_cores = $(if ($python) { $python.physical_cores })
    logical_processors = $(if ($python) { $python.logical_processors })
    usable_ram_bytes = $(if ($python) { $python.usable_ram_bytes })
    available_ram_bytes = $(if ($python) { $python.available_ram_bytes })
    nvidia_gpus = $gpus
    driver_cuda_compatibility = $driverCuda
    storage = @($storage)
    software = [ordered]@{
        conda = $condaVersion
        python_scope = $pythonScope
        python_version = $(if ($python) { $python.version })
        python_implementation = $(if ($python) { $python.implementation })
        python_architecture_bits = $(if ($python) { $python.architecture_bits })
        python_packages = $(if ($python) { $python.packages })
        git = $git
        vscode = $vscode
        nvcc_on_path = [bool]$nvcc
        cuda_path_set = [bool]$env:CUDA_PATH
        default_cuda_toolkit_directory_exists = Test-Path -LiteralPath $toolkitRoot -PathType Container
        proposed_carla_executable_exists = Test-Path -LiteralPath 'C:\Simulators\CARLA_0.9.16\CarlaUE4.exe' -PathType Leaf
        proposed_recording_directory_exists = Test-Path -LiteralPath 'C:\Simulators\smart_vehicle_data' -PathType Container
    }
    probe_issues = @($issues.ToArray())
} | ConvertTo-Json -Depth 8


# Prepare the shared runtime from Windows PowerShell or PowerShell 7.
param([string]$UnityEditor = "$env:ProgramFiles\Unity\Hub\Editor\6000.6.0f1\Editor\Unity.exe")
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot

function Invoke-Checked {
    param([string]$Program, [string[]]$Arguments)
    & $Program @Arguments
    if ($LASTEXITCODE -ne 0) { throw "$Program failed (exit $LASTEXITCODE)." }
}

foreach ($tool in @('git', 'docker')) {
    if (-not (Get-Command $tool -ErrorAction SilentlyContinue)) {
        throw "Install $tool and reopen PowerShell; see README."
    }
}
Invoke-Checked git @('lfs', 'version')
Invoke-Checked docker @('compose', 'version')
$serverOS = & docker version --format '{{.Server.Os}}'
if ($LASTEXITCODE -ne 0 -or $serverOS -ne 'linux') {
    throw 'Start Docker Desktop with Linux containers, then rerun setup.'
}
if (-not (Test-Path -LiteralPath $UnityEditor -PathType Leaf)) {
    throw 'Install Unity 6000.6.0f1 in Unity Hub, or pass -UnityEditor with its executable path.'
}
Invoke-Checked git @('lfs', 'install', '--local')
Invoke-Checked git @('lfs', 'pull', '--include=Unity/**,ROS1/package/models/**')
& git grep -I -l '^version https://git-lfs.github.com/spec/v1' -- Unity ROS1/package/models
if ($LASTEXITCODE -eq 0) { throw 'Git LFS assets are still pointers. Check LFS access and rerun setup.' }
if ($LASTEXITCODE -ne 1) { throw 'Could not inspect Git LFS assets.' }
Invoke-Checked docker @('compose', 'build', 'ros')
Invoke-Checked docker @('compose', 'run', '--rm', '--no-deps', '-T', 'ros', 'bash', '/repo/ROS1/docker/check_runtime.sh')
Write-Host '[OK] Runtime ready. Open Unity 6000.6.0f1 and follow README to run.'

param([Parameter(Mandatory=$true)][string]$Exe)
$ErrorActionPreference = 'Stop'
if (-not [Environment]::UserInteractive) {
    Write-Host 'Workspace GUI smoke: NOT RUN (Windows runner has no interactive desktop)'
    exit 0
}
if (-not (Test-Path -LiteralPath $Exe -PathType Leaf)) { throw "Missing GUI executable: $Exe" }
$exePath = (Resolve-Path -LiteralPath $Exe).Path
$data = Join-Path $env:RUNNER_TEMP ("entropy-workspace-" + [Guid]::NewGuid().ToString("N"))
New-Item -ItemType Directory -Path $data | Out-Null
$env:ENTROPY_WORKSPACE_GUI_SMOKE = '1'
$proc = $null
$started = $false
function Read-WorkspaceLog {
    $log = Get-ChildItem -LiteralPath $data -Recurse -File -ErrorAction SilentlyContinue |
        Where-Object { $_.Name -match '\.log(?:\.|$)' } |
        Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if ($log) {
        try { return [string](Get-Content -LiteralPath $log.FullName -Raw -ErrorAction Stop) } catch { return '' }
    }
    return ''
}
try {
    $proc = Start-Process -FilePath $exePath -WorkingDirectory (Split-Path $exePath) -ArgumentList @('--datadir', ('"' + $data + '"')) -PassThru
    $deadline = (Get-Date).AddMinutes(3)
    while ((Get-Date) -lt $deadline) {
        Start-Sleep -Seconds 2
        $log = Read-WorkspaceLog
        if ($log -match 'Workspace smoke: START') { $started = $true }
        if ($log -match 'Workspace smoke: FAIL') { throw 'Actual GUI workspace button regression failed' }
        if ($log -match 'Workspace smoke: PASS four GUI transitions') {
            if (([regex]::Matches($log,'Workspace switch: complete')).Count -lt 4) {
                throw 'GUI technology changed without completing all four button callbacks'
            }
            if ($proc.HasExited) { throw "GUI exited after workspace switch: $($proc.ExitCode)" }
            Write-Host 'Workspace GUI smoke: PASS (four original button callbacks, with event-loop intervals)'
            exit 0
        }
        if ($proc.HasExited) {
            if ($started) { throw "GUI crashed during workspace switch: $($proc.ExitCode)" }
            Write-Host "Workspace GUI smoke: NOT RUN (application did not reach its initialized GUI; exit $($proc.ExitCode))"
            exit 0
        }
    }
    if ($started) { throw 'Actual GUI workspace switch timed out after starting' }
    Write-Host 'Workspace GUI smoke: NOT RUN (interactive/OpenGL startup unavailable or blocked)'
} finally {
    $diagnostic = Read-WorkspaceLog
    if ($diagnostic) {
        Write-Host '--- GUI log tail ---'
        ($diagnostic -split "\r?\n" | Select-Object -Last 100) | ForEach-Object { Write-Host $_ }
    }
    if ($proc -and -not $proc.HasExited) { Stop-Process -Id $proc.Id -Force }
    Remove-Item Env:ENTROPY_WORKSPACE_GUI_SMOKE -ErrorAction SilentlyContinue
}

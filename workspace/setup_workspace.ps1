# Sets up the unified BTP workspace on Jayanth's Windows PC.
# Safe to re-run: it never moves, deletes or overwrites existing files.
# Usage (PowerShell):  powershell -ExecutionPolicy Bypass -File setup_workspace.ps1
#   optional: -Root D:\btp-workspace -Hermes D:\hermes\btp-aws-workspace -Legacy D:\prime-agent-harness\btp

param(
    [string]$Root   = "D:\btp-workspace",
    [string]$Hermes = "D:\hermes\btp-aws-workspace",
    [string]$Legacy = "D:\prime-agent-harness\btp",
    [string]$RepoUrl = "https://github.com/JayanthMalladi/btp-kobuko-dual-arm.git",
    [string]$Branch = "claude/project-thread-6fjj80"
)
$ErrorActionPreference = "Stop"

function Say($m) { Write-Host "[setup] $m" }

New-Item -ItemType Directory -Force -Path $Root, "$Root\specs", "$Root\logs" | Out-Null

# 1. Repo (handoff docs, old cloud notes, Oct 7-DOF code)
$repo = Join-Path $Root "repo"
if (-not (Test-Path $repo)) {
    Say "Cloning repo into $repo"
    git clone $RepoUrl $repo
} else { Say "Repo already present, pulling"; git -C $repo pull --ff-only }
if (-not (Test-Path "$repo\docs\handoff\README.md")) {
    Say "Handoff docs not on the default branch yet (PR not merged); checking out $Branch"
    git -C $repo fetch origin $Branch
    git -C $repo checkout $Branch
}

# 2. Links to the existing folders (junctions: nothing is moved, Hermes paths keep working)
foreach ($pair in @(@("hermes", $Hermes), @("legacy", $Legacy))) {
    $link = Join-Path $Root $pair[0]; $target = $pair[1]
    if (Test-Path $link) { Say "$link already exists, leaving it" }
    elseif (Test-Path $target) { New-Item -ItemType Junction -Path $link -Target $target | Out-Null; Say "Linked $link -> $target" }
    else { Write-Warning "$target not found; skipped $link" }
}

# 3. Coordinator instructions for Codex at the workspace root (Codex reads AGENTS.md from the folder it starts in)
function CopyIfMissing($src, $dst) {
    if (Test-Path $dst) { Say "$dst exists, not overwriting" } else { Copy-Item $src $dst; Say "Wrote $dst" }
}
CopyIfMissing "$repo\workspace\AGENTS.coordinator.md" "$Root\AGENTS.md"
CopyIfMissing "$repo\workspace\REVISIONS.md"          "$Root\REVISIONS.md"
if (-not (Test-Path "$Root\logs\COORDINATOR_LOG.md")) {
    Set-Content "$Root\logs\COORDINATOR_LOG.md" "# Coordinator log`n`nNewest first. One entry per spec, dispatch, result, correction or decision.`n`n## $(Get-Date -Format yyyy-MM-dd)`n- Workspace created by setup_workspace.ps1. Codex takes over as coordinator.`n"
    Say "Wrote logs\COORDINATOR_LOG.md"
}

Say "Done. Next: open Codex in $Root and give it the first prompt from repo\workspace\README.md"

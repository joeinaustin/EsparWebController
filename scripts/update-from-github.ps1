$ErrorActionPreference = 'Stop'

function Invoke-Git {
    param(
        [Parameter(Mandatory = $true)]
        [string[]]$Arguments,
        [switch]$Capture
    )

    if ($Capture) {
        $output = & git @Arguments 2>&1
        $exitCode = $LASTEXITCODE
        if ($exitCode -ne 0) {
            throw ("git {0} failed:`n{1}" -f ($Arguments -join ' '), ($output -join "`n"))
        }
        return ($output -join "`n").Trim()
    }

    & git @Arguments
    if ($LASTEXITCODE -ne 0) {
        throw ("git {0} failed." -f ($Arguments -join ' '))
    }
}

$exitCode = 0
try {
    $repoRoot = Invoke-Git -Arguments @('rev-parse', '--show-toplevel') -Capture
    Push-Location -LiteralPath $repoRoot
    try {
        $remote = Invoke-Git -Arguments @('remote', 'get-url', 'origin') -Capture
        if (-not [regex]::IsMatch(
            $remote,
            '(?i)(?:github\.com[:/])joeinaustin/EsparWebController(?:\.git)?/?$'
        )) {
            throw "origin does not point to joeinaustin/EsparWebController: $remote"
        }

        $changes = Invoke-Git -Arguments @('status', '--porcelain', '--untracked-files=normal') -Capture
        if (-not [string]::IsNullOrWhiteSpace($changes)) {
            Write-Host 'Working tree is not clean; refusing to change branches or pull.'
            Write-Host $changes
            throw 'Commit or otherwise preserve local changes, then run the update again.'
        }

        Write-Host "Fetching updates for $repoRoot"
        Invoke-Git -Arguments @('fetch', 'origin')

        $branch = Invoke-Git -Arguments @('branch', '--show-current') -Capture
        if ($branch -ne 'main') {
            Write-Host "Switching from '$branch' to main."
            Invoke-Git -Arguments @('switch', 'main')
        }

        $counts = Invoke-Git -Arguments @('rev-list', '--left-right', '--count', 'main...origin/main') -Capture
        $countParts = $counts -split '\s+'
        if ($countParts.Count -ne 2) {
            throw "Could not determine whether local main has unpushed commits: $counts"
        }
        $ahead = [int]$countParts[0]
        if ($ahead -gt 0) {
            throw "Local main is ahead of origin/main by $ahead commit(s). Push or preserve those commits before updating."
        }

        Invoke-Git -Arguments @('pull', '--ff-only', 'origin', 'main')
        Invoke-Git -Arguments @('status', '--short', '--branch')
        Write-Host 'Update complete. Read HANDOFF.md before continuing.'
    }
    finally {
        Pop-Location
    }
}
catch {
    [Console]::Error.WriteLine("Update stopped: {0}", $_.Exception.Message)
    $exitCode = 1
}

exit $exitCode

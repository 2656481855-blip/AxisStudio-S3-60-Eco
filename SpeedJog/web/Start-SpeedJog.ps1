[CmdletBinding()]
param([switch]$NoOpen, [switch]$CheckOnly, [switch]$NoObserve, [switch]$WarmVision)
$ErrorActionPreference = 'Stop'
$url = 'http://127.0.0.1:8786/'
$launchLog = Join-Path $PSScriptRoot 'launch-error.txt'

function Get-SpeedJogHealth {
    try { return Invoke-RestMethod -Uri ($url + 'health') -TimeoutSec 1 }
    catch { return $null }
}

try {
    # Only helper paths/settings are read here. This script never reads passwords
    # or decrypts DPAPI credentials; that belongs to the SSH_ASKPASS helper.
    $authDirectory = Join-Path $env:LOCALAPPDATA 'AxisSpeedJog'
    $askpassPath = Join-Path $authDirectory 'AskPass.exe'
    $credentialPath = Join-Path $authDirectory 'credential.bin'
    if ((Test-Path -LiteralPath $askpassPath -PathType Leaf) -and (Test-Path -LiteralPath $credentialPath -PathType Leaf)) {
        $env:SSH_ASKPASS = $askpassPath
        $env:SSH_ASKPASS_REQUIRE = 'force'
        $env:DISPLAY = 'axis-speedjog'
        $env:SPEEDJOG_CREDENTIAL_FILE = $credentialPath
    }
    foreach ($name in @('SSH_ASKPASS', 'SSH_ASKPASS_REQUIRE', 'DISPLAY', 'SPEEDJOG_CREDENTIAL_FILE')) {
        if (-not [Environment]::GetEnvironmentVariable($name, 'Process')) {
            $value = [Environment]::GetEnvironmentVariable($name, 'User')
            if (-not $value) { $value = [Environment]::GetEnvironmentVariable($name, 'Machine') }
            if ($value) { [Environment]::SetEnvironmentVariable($name, $value, 'Process') }
        }
    }
    if ($env:SSH_ASKPASS -and -not (Test-Path -LiteralPath $env:SSH_ASKPASS -PathType Leaf)) {
        throw 'SSH_ASKPASS points to a missing helper. Configure the helper path before launching.'
    }
    if ($env:SSH_ASKPASS -and -not $env:SSH_ASKPASS_REQUIRE) { $env:SSH_ASKPASS_REQUIRE = 'force' }
    if ($env:SSH_ASKPASS -and -not $env:DISPLAY) { $env:DISPLAY = 'speedjog:0' }

    $relayPath = Join-Path $PSScriptRoot 'relay.py'
    if (-not (Test-Path -LiteralPath $relayPath -PathType Leaf)) { throw 'relay.py is missing.' }
    $pythonCommand = Get-Command python.exe -CommandType Application -ErrorAction Stop | Select-Object -First 1
    if ($CheckOnly) {
        [pscustomobject]@{ Relay = $relayPath; Python = $pythonCommand.Source; AskPassConfigured = [bool]$env:SSH_ASKPASS; URL = $url }
        return
    }

    $health = Get-SpeedJogHealth
    if ($health -and $health.app -ne 'SpeedJog') { throw 'Port 8786 is already occupied by a different application.' }
    if (-not $health) {
        $stdout = Join-Path $PSScriptRoot 'relay.stdout.log'
        $stderr = Join-Path $PSScriptRoot 'relay.stderr.log'
        # The child opens only the local HTTP server. Entering a session is a
        # separate, explicit browser action. All credentials remain in helpers.
        $relayArguments = @('-B', ('"' + $relayPath + '"'))
        if ($NoObserve) { $relayArguments += '--no-observe' }
        if ($WarmVision) { $relayArguments += '--warm-vision' }
        $process = Start-Process -FilePath $pythonCommand.Source -ArgumentList $relayArguments `
            -WorkingDirectory $PSScriptRoot -WindowStyle Hidden -PassThru `
            -RedirectStandardOutput $stdout -RedirectStandardError $stderr
        $limit = [DateTime]::UtcNow.AddSeconds(30)
        do {
            Start-Sleep -Milliseconds 150
            $health = Get-SpeedJogHealth
            $process.Refresh()
            if ($process.HasExited -and -not $health) { throw 'The local relay could not start. See relay.stderr.log.' }
        } while (-not $health -and [DateTime]::UtcNow -lt $limit)
        if (-not $health -or $health.app -ne 'SpeedJog') { throw 'The local SpeedJog service did not become ready on 8786.' }
    }
    if (-not $NoOpen) { Start-Process -FilePath $url }
} catch {
    $message = 'SpeedJog launcher: ' + $_.Exception.Message
    $message | Set-Content -LiteralPath $launchLog -Encoding UTF8
    if (-not $CheckOnly) {
        Add-Type -AssemblyName System.Windows.Forms
        [void][System.Windows.Forms.MessageBox]::Show($message, 'SpeedJog', 'OK', 'Error')
    }
    throw
}

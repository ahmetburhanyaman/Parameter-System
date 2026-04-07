[CmdletBinding()]
param(
    [switch]$SkipReboot
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

function Assert-Admin {
    $identity = [Security.Principal.WindowsIdentity]::GetCurrent()
    $principal = New-Object Security.Principal.WindowsPrincipal($identity)
    if (-not $principal.IsInRole([Security.Principal.WindowsBuiltinRole]::Administrator)) {
        throw "Run this script from an Administrator PowerShell window."
    }
}

function Set-RegDword {
    param(
        [Parameter(Mandatory = $true)][string]$Path,
        [Parameter(Mandatory = $true)][string]$Name,
        [Parameter(Mandatory = $true)][int]$Value
    )

    if (-not (Test-Path $Path)) {
        New-Item -Path $Path -Force | Out-Null
    }

    New-ItemProperty -Path $Path -Name $Name -PropertyType DWord -Value $Value -Force | Out-Null
    Write-Host "Set $Path\$Name = $Value"
}

function Disable-FeatureIfPresent {
    param(
        [Parameter(Mandatory = $true)][string]$FeatureName
    )

    try {
        $feature = Get-WindowsOptionalFeature -Online -FeatureName $FeatureName -ErrorAction Stop
    } catch {
        Write-Host "Feature not present, skipping: $FeatureName"
        return
    }

    if ($feature.State -eq "Disabled") {
        Write-Host "Already disabled: $FeatureName"
        return
    }

    Disable-WindowsOptionalFeature -Online -FeatureName $FeatureName -NoRestart | Out-Null
    Write-Host "Disabled feature: $FeatureName"
}

function Show-DeviceGuardStatus {
    try {
        Get-CimInstance -ClassName Win32_DeviceGuard -Namespace root\Microsoft\Windows\DeviceGuard |
            Format-List SecurityServicesConfigured,SecurityServicesRunning,VirtualizationBasedSecurityStatus,RequirePlatformSecurityFeatures
    } catch {
        Write-Warning "Unable to read Win32_DeviceGuard state: $($_.Exception.Message)"
    }
}

Assert-Admin

Write-Host "Disabling VMware-conflicting hypervisor and VBS settings..." -ForegroundColor Cyan

& bcdedit /set hypervisorlaunchtype off
& bcdedit /set vsmlaunchtype off

$features = @(
    "Microsoft-Hyper-V-All",
    "VirtualMachinePlatform",
    "HypervisorPlatform",
    "Microsoft-Windows-Subsystem-Linux",
    "Containers-DisposableClientVM"
)

foreach ($featureName in $features) {
    Disable-FeatureIfPresent -FeatureName $featureName
}

Set-RegDword -Path "HKLM:\SYSTEM\CurrentControlSet\Control\DeviceGuard" -Name "EnableVirtualizationBasedSecurity" -Value 0
Set-RegDword -Path "HKLM:\SOFTWARE\Policies\Microsoft\Windows\DeviceGuard" -Name "EnableVirtualizationBasedSecurity" -Value 0
Set-RegDword -Path "HKLM:\SYSTEM\CurrentControlSet\Control\Lsa" -Name "LsaCfgFlags" -Value 0
Set-RegDword -Path "HKLM:\SOFTWARE\Policies\Microsoft\Windows\DeviceGuard" -Name "LsaCfgFlags" -Value 0
Set-RegDword -Path "HKLM:\SYSTEM\CurrentControlSet\Control\DeviceGuard\Scenarios\HypervisorEnforcedCodeIntegrity" -Name "Enabled" -Value 0
Set-RegDword -Path "HKLM:\SYSTEM\CurrentControlSet\Control\DeviceGuard\Scenarios\CredentialGuard" -Name "Enabled" -Value 0

Write-Host ""
Write-Host "Device Guard state before reboot:" -ForegroundColor Yellow
Show-DeviceGuardStatus

Write-Host ""
Write-Host "Manual checks to keep disabled:" -ForegroundColor Yellow
Write-Host "  - Windows Security > Device security > Core isolation > Memory integrity = Off"
Write-Host "  - gpedit.msc > Computer Configuration > Administrative Templates > System > Device Guard > Turn On Virtualization Based Security = Disabled"

if ($SkipReboot) {
    Write-Host ""
    Write-Host "Changes staged. Reboot the Windows host manually before retesting VMware graphics." -ForegroundColor Green
    exit 0
}

Write-Host ""
Write-Host "Rebooting Windows host in 10 seconds..." -ForegroundColor Green
Start-Sleep -Seconds 10
Restart-Computer -Force

[CmdletBinding()]
param()

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

Write-Host "Windows host hypervisor status" -ForegroundColor Cyan
Write-Host ""
systeminfo | findstr /i hypervisor

Write-Host ""
Write-Host "BCDEdit hypervisor launch settings" -ForegroundColor Cyan
Write-Host ""
& bcdedit /enum "{current}" | findstr /i "hypervisorlaunchtype vsmlaunchtype"

Write-Host ""
Write-Host "Windows optional features" -ForegroundColor Cyan
Write-Host ""
$features = @(
    "Microsoft-Hyper-V-All",
    "VirtualMachinePlatform",
    "HypervisorPlatform",
    "Microsoft-Windows-Subsystem-Linux",
    "Containers-DisposableClientVM"
)

foreach ($featureName in $features) {
    try {
        $feature = Get-WindowsOptionalFeature -Online -FeatureName $featureName -ErrorAction Stop
        "{0,-36} {1}" -f $feature.FeatureName, $feature.State
    } catch {
        "{0,-36} NotPresent" -f $featureName
    }
}

Write-Host ""
Write-Host "Device Guard / VBS status" -ForegroundColor Cyan
Write-Host ""
Get-CimInstance -ClassName Win32_DeviceGuard -Namespace root\Microsoft\Windows\DeviceGuard |
    Format-List SecurityServicesConfigured,SecurityServicesRunning,VirtualizationBasedSecurityStatus,RequirePlatformSecurityFeatures

Write-Host ""
Write-Host "Success target:" -ForegroundColor Green
Write-Host "  - systeminfo should not say 'A hypervisor has been detected'"
Write-Host "  - VirtualizationBasedSecurityStatus should not be active"
Write-Host "  - SecurityServicesRunning should not show Credential Guard / HVCI-backed services"

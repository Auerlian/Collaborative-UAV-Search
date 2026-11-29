<#
.SYNOPSIS
    Exposes (or removes) TCP port 8765 from Windows Wi-Fi/LAN into WSL2 for Distributed Bayesian Optimization.

.EXAMPLE
    # Run in Administrator PowerShell on Laptop 1 BEFORE starting:
    .\expose_bo_port.ps1

    # Run in Administrator PowerShell when DONE to remove port-forwarding & firewall rule:
    .\expose_bo_port.ps1 -Remove
#>
param(
    [int]$Port = 8765,
    [string]$Distro = "Ubuntu-24.04",
    [switch]$Remove
)

$RuleName = "BO_Coordinator_$Port"

$isAdmin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole(
    [Security.Principal.WindowsBuiltInRole]::Administrator
)
if (-not $isAdmin) {
    Write-Error "Please run this script in an Administrator PowerShell window."
    exit 1
}

if ($Remove) {
    netsh interface portproxy delete v4tov4 listenaddress=0.0.0.0 listenport=$Port | Out-Null
    Remove-NetFirewallRule -DisplayName $RuleName -ErrorAction SilentlyContinue
    Write-Host "Removed port proxy and firewall rule for TCP port $Port." -ForegroundColor Green
    exit 0
}

$wslRaw = (wsl -d $Distro hostname -I 2>$null)
if (-not $wslRaw) {
    $wslRaw = (wsl hostname -I 2>$null)
}
$wslIp = ($wslRaw -split '\s+' | Where-Object { $_ -match '^\d+\.\d+\.\d+\.\d+$' } | Select-Object -First 1)
if (-not $wslIp) {
    Write-Error "Could not detect WSL2 IP address. Make sure WSL is running."
    exit 1
}

netsh interface portproxy delete v4tov4 listenaddress=0.0.0.0 listenport=$Port 2>$null | Out-Null
netsh interface portproxy add v4tov4 listenaddress=0.0.0.0 listenport=$Port connectaddress=$wslIp connectport=$Port | Out-Null

Remove-NetFirewallRule -DisplayName $RuleName -ErrorAction SilentlyContinue
New-NetFirewallRule -DisplayName $RuleName -Direction Inbound -Action Allow -Protocol TCP -LocalPort $Port | Out-Null

$lanIps = Get-NetIPAddress -AddressFamily IPv4 |
    Where-Object { $_.IPAddress -notmatch '^(127\.|169\.254\.)' -and $_.InterfaceAlias -notmatch 'vEthernet|WSL|Loopback' } |
    Select-Object -ExpandProperty IPAddress

Write-Host "================================================================" -ForegroundColor Cyan
Write-Host " Exposed Windows TCP :$Port -> WSL2 ($wslIp`:$Port)" -ForegroundColor Green
Write-Host "----------------------------------------------------------------" -ForegroundColor Cyan
foreach ($ip in $lanIps) {
    Write-Host " Partner Worker Command:" -ForegroundColor Yellow
    Write-Host "   ros2 run drone_flight drone_flight_test --no-gui --worker http://$ip`:$Port"
    Write-Host " Partner Monitor Command:" -ForegroundColor Yellow
    Write-Host "   python3 bo_monitor.py http://$ip`:$Port"
}
Write-Host "----------------------------------------------------------------" -ForegroundColor Cyan
Write-Host " When finished, unexpose with: .\expose_bo_port.ps1 -Remove" -ForegroundColor Gray
Write-Host "================================================================" -ForegroundColor Cyan

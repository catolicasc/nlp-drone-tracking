# Oracle Vision V2 — Isaac Sim + Pegasus no Windows, PX4/ROS 2 no WSL2.
#
# Sobe apps/isaac_app/standalone/main.py no Python do Isaac Sim com a ponte
# ROS 2 (Fast DDS) apontando para o WSL. O PX4 SITL conecta no Pegasus via
# TCP 4560 (config/sim.yaml: px4.autolaunch=false, connection_ip=0.0.0.0).
#
# Uso (PowerShell ou duplo clique em v2_start_sim.bat):
#   scripts\win\v2_start_sim.ps1 [--headless] [--timeout SEG]
# Pelo WSL: ./scripts/v2_start_sim.sh (despacha para este arquivo).
#
# Variáveis lidas do .env (raiz do repo), todas opcionais:
#   ISAAC_SIM_PATH  (default C:\projs\isaac)      pasta com python.bat
#   PEGASUS_PATH    (default C:\projs\PegasusSimulator)
#   WSL_DISTRO      (default Ubuntu-24.04)         distro cujo IP vira ROS_STATIC_PEERS
#   ROS_DOMAIN_ID   (default 0)

$ErrorActionPreference = "Stop"

$ProjectRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path

# ---- .env ----------------------------------------------------------------
$envFile = Join-Path $ProjectRoot ".env"
if (Test-Path $envFile) {
    foreach ($line in Get-Content $envFile) {
        $t = $line.Trim()
        if ($t -eq "" -or $t.StartsWith("#")) { continue }
        $i = $t.IndexOf("=")
        if ($i -lt 1) { continue }
        $k = $t.Substring(0, $i).Trim()
        $v = $t.Substring($i + 1).Trim().Trim('"').Trim("'")
        if (-not [Environment]::GetEnvironmentVariable($k)) {
            [Environment]::SetEnvironmentVariable($k, $v)
        }
    }
}

# ---- argumentos ----------------------------------------------------------
for ($a = 0; $a -lt $args.Count; $a++) {
    switch ($args[$a]) {
        "--headless" { $env:HEADLESS = "1" }
        "--timeout"  { $a++; $env:SIM_TIMEOUT_S = [string]$args[$a] }
        default      { Write-Host "[aviso] argumento ignorado: $($args[$a])" }
    }
}

# ---- Isaac Sim -----------------------------------------------------------
$isaac = $env:ISAAC_SIM_PATH
if (-not $isaac) { $isaac = "C:\projs\isaac" }
$isaac = $isaac -replace "/", "\"
$isaacPython = Join-Path $isaac "python.bat"
if (-not (Test-Path $isaacPython)) {
    throw "python.bat do Isaac Sim não encontrado em '$isaac'. Ajuste ISAAC_SIM_PATH no .env."
}
$env:ISAAC_SIM_PATH = $isaac

if (-not $env:PEGASUS_PATH) { $env:PEGASUS_PATH = "C:\projs\PegasusSimulator" }
$env:PEGASUS_PATH = $env:PEGASUS_PATH -replace "/", "\"

# ---- rede ROS 2 → WSL ----------------------------------------------------
$distro = $env:WSL_DISTRO
if (-not $distro) { $distro = "Ubuntu-24.04" }
$wslIp = ""
try {
    $out = & wsl.exe -d $distro -- hostname -I 2>$null
    if ($out) { $wslIp = ([string]$out).Trim().Split(" ")[0] }
} catch { }
if (-not $wslIp) {
    Write-Host "[aviso] não consegui obter o IP do WSL ($distro); a ponte ROS 2 só funcionará localmente."
}

$env:RMW_IMPLEMENTATION = "rmw_fastrtps_cpp"
# Perfil Fast DDS: datagramas <= MTU (sem fragmentação IP na vNIC do WSL2) e
# publicação assíncrona — sem isso a câmera (Image ~1,5 MB) não chega ao WSL.
$ddsProfile = Join-Path $ProjectRoot "config/fastdds_wsl_bridge.xml"
if ((Test-Path $ddsProfile) -and -not $env:FASTRTPS_DEFAULT_PROFILES_FILE) {
    $env:FASTRTPS_DEFAULT_PROFILES_FILE = $ddsProfile
}
if ($wslIp) { $env:ROS_STATIC_PEERS = $wslIp }
# Não definir ROS_DISTRO: o setup_ros_env.bat do Isaac só injeta as libs ROS 2
# embutidas (jazzy) quando a variável NÃO existe no ambiente.
if ($env:ROS_DISTRO) { Remove-Item Env:ROS_DISTRO }
if (-not $env:ROS_DOMAIN_ID) { $env:ROS_DOMAIN_ID = "0" }
$env:PYTHONUNBUFFERED = "1"

$mainPy = Join-Path $ProjectRoot "apps\isaac_app\standalone\main.py"

Write-Host "==> Oracle Vision V2: Isaac Sim + Pegasus (Windows)"
Write-Host "    ISAAC_SIM_PATH=$isaac"
Write-Host "    PEGASUS_PATH=$($env:PEGASUS_PATH)"
Write-Host "    ROS bundled=jazzy RMW=$($env:RMW_IMPLEMENTATION) DOMAIN=$($env:ROS_DOMAIN_ID) peer WSL=$wslIp"
if ($env:HEADLESS) { Write-Host "    HEADLESS=1" }
if ($env:SIM_TIMEOUT_S) { Write-Host "    SIM_TIMEOUT_S=$($env:SIM_TIMEOUT_S)" }
Write-Host "    FASTRTPS_DEFAULT_PROFILES_FILE=$($env:FASTRTPS_DEFAULT_PROFILES_FILE)"
Write-Host "    PX4: aguardando conexão TCP 4560 vinda do WSL (./scripts/v2_start_px4.sh)"
Write-Host ""

Set-Location $ProjectRoot
& $isaacPython $mainPy
exit $LASTEXITCODE

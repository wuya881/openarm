$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path $PSScriptRoot -Parent
$sourceRoot = Join-Path $projectRoot 'ros'
$destination = Join-Path $projectRoot 'public/downloads/openarm-web-ros.zip'
New-Item -ItemType Directory -Force -Path (Split-Path $destination) | Out-Null
$fileNames = @(
    'coordinator.py', 'coordinator_core.py', 'jog_core.py', 'servo_jog.py',
    'official_ik.py', 'ik_process.py', 'collision_speed.py', 'servo_config.py', 'launch-servo.py',
    'start-coordinator.sh', 'start-servo.sh', 'install-ik.sh',
    'requirements-ik.txt', 'README.md'
    'real_coordinator.py', 'real_core.py', 'real_power.py', 'start-real.sh'
)
Add-Type -AssemblyName System.IO.Compression
$stream = [System.IO.File]::Open($destination, [System.IO.FileMode]::Create)
$archive = [System.IO.Compression.ZipArchive]::new($stream, [System.IO.Compression.ZipArchiveMode]::Create)
try {
    foreach ($name in $fileNames) {
        $content = [System.IO.File]::ReadAllText((Join-Path $sourceRoot $name)).Replace("`r`n", "`n")
        $entry = $archive.CreateEntry($name, [System.IO.Compression.CompressionLevel]::Optimal)
        $writer = [System.IO.StreamWriter]::new($entry.Open(), [System.Text.UTF8Encoding]::new($false))
        try { $writer.Write($content) } finally { $writer.Dispose() }
    }
} finally {
    $archive.Dispose()
    $stream.Dispose()
}
$file = Get-Item -LiteralPath $destination
[pscustomobject]@{ Path = $file.FullName; Bytes = $file.Length; SHA256 = (Get-FileHash -LiteralPath $destination -Algorithm SHA256).Hash }

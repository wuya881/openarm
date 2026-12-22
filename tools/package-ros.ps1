$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path $PSScriptRoot -Parent
$sourceRoot = Join-Path $projectRoot 'ros'
$destination = Join-Path $projectRoot 'public/downloads/openarm-web-ros.zip'
$fileNames = @(
    'passive_gripper.py',
    'coordinator.py', 'coordinator_core.py', 'jog_core.py', 'servo_jog.py',
    'official_ik.py', 'ik_process.py', 'collision_speed.py', 'servo_config.py', 'launch-servo.py', 'HEAD_CAMERA_DEPLOY.md',
    'probe_official_v1.py', 'wrist_alignment_probe.py', 'dora_v1_real.py', 'dora_v1_motion.py', 'dora_live_feedback.py',
    'dora_capture_driver.py', 'fruit_capture.py', 'capture_quality.py', 'openarm_capture_dataset.py', 'convert_fruit_dataset.py',
    'voice_commands.py', 'capture_export.py',
    'training/__init__.py', 'training/tasks.py', 'training/convert.py', 'training/bundle.py',
    'training/train_act.py', 'training/evaluate.py', 'training/README.md',
    'webxr_simulation.py', 'simulation_v1.urdf', 'official_workspace.mjs', 'workspace_transport.mjs', 'SIMULATION_DEPLOY.md',
    'official_position.py', 'position_process.py', 'position_worker.py', 'vr_official.py', 'OFFICIAL_IK_DEPLOY.md',
    'start-coordinator.sh', 'start-servo.sh', 'install-ik.sh',
    'requirements-ik.txt', 'README.md'
    'real_coordinator.py', 'real_core.py', 'real_power.py', 'start-real.sh'
    'vr_core.py', 'vr_kinematics.py', 'vr_servo.py', 'vr_reference.py'
    'vr_validity.py', 'probe_vr_validity.py'
    'official_webxr_core.py', 'official_webxr_bridge.py', 'official_webxr_assets.py',
    'official_webxr_server.py', 'start-official-webxr.sh', 'start-linux.sh', 'LINUX_DEPLOY.md'
    'dora_workbench.py', 'dora_can_v1.py', 'dora_start_pose.py', 'start-dora-workbench.sh', 'linux_workbench.py', 'head_camera.py', 'setup_cameras.py'
    'official_robot_model.js', 'official_robot_model.json'
    'MODEL_LICENSE.txt', 'gravity_model.py', 'gravity_preview.py'
    'gravity_export.py', 'gravity_prepare.py', 'gravity_guard.py', 'gravity_session.py'
    'build-gravity.sh', 'start-demo-with-gravity.sh', 'start-gravity.sh'
    'GRAVITY_DEPLOY.md'
    'gravity_runtime/CMakeLists.txt', 'gravity_runtime/package.xml', 'gravity_runtime/plugin.xml'
    'gravity_runtime/controller.cpp', 'gravity_runtime/include/model.hpp', 'gravity_runtime/include/safety.hpp'
    'gravity_runtime/tests/test_safety.cpp', 'gravity_runtime/README.md'
    'ros_environment.sh', 'build-servo-runtime.sh'
    'servo_runtime/CMakeLists.txt', 'servo_runtime/servo_node.cpp', 'servo_runtime/README.md', 'servo_runtime/test_protocol.py'
)
$thirdParty = Join-Path $projectRoot 'node_modules'
$workbenchFiles = @{
    'index.html' = Join-Path $sourceRoot 'workbench/index.html'
    'workspace.css' = Join-Path $sourceRoot 'workbench/workspace.css'
    'grippers.mjs' = Join-Path $sourceRoot 'workbench/grippers.mjs'
    'preview-core.mjs' = Join-Path $sourceRoot 'workbench/preview-core.mjs'
    'fruit-capture.mjs' = Join-Path $sourceRoot 'workbench/fruit-capture.mjs'
    'models.mjs' = Join-Path $sourceRoot 'workbench/models.mjs'
    'voice-commands.mjs' = Join-Path $sourceRoot 'workbench/voice-commands.mjs'
    'wrist-xr-camera.mjs' = Join-Path $sourceRoot 'workbench/wrist-xr-camera.mjs'
    'workspace.mjs' = Join-Path $sourceRoot 'official_workspace.mjs'
    'robot.urdf' = Join-Path $sourceRoot 'simulation_v1.urdf'
    'vendor/three.module.js' = Join-Path $thirdParty 'three/build/three.module.js'
    'vendor/three.core.js' = Join-Path $thirdParty 'three/build/three.core.js'
    'vendor/three-LICENSE.txt' = Join-Path $thirdParty 'three/LICENSE'
    'vendor/urdf/URDFLoader.js' = Join-Path $thirdParty 'urdf-loader/src/URDFLoader.js'
    'vendor/urdf/URDFClasses.js' = Join-Path $thirdParty 'urdf-loader/src/URDFClasses.js'
    'vendor/urdf/README.md' = Join-Path $thirdParty 'urdf-loader/README.md'
}
foreach ($name in 'controls/OrbitControls.js', 'loaders/ColladaLoader.js', 'loaders/STLLoader.js', 'loaders/TGALoader.js') {
    $workbenchFiles["vendor/addons/$name"] = Join-Path $thirdParty "three/examples/jsm/$name"
}
$modelRoot = (Get-Item -LiteralPath (Join-Path $projectRoot 'public/model/openarm_description')).FullName
foreach ($asset in (Get-ChildItem -LiteralPath $modelRoot -File -Recurse)) {
    $relative = $asset.FullName.Substring($modelRoot.Length + 1).Replace('\', '/')
    $workbenchFiles["robot-assets/$relative"] = $asset.FullName
}
foreach ($name in $fileNames) {
    if (-not (Test-Path -LiteralPath (Join-Path $sourceRoot $name) -PathType Leaf)) { throw "Missing package source: $name" }
}
foreach ($path in $workbenchFiles.Values) {
    if (-not (Test-Path -LiteralPath $path -PathType Leaf)) { throw "Missing workbench asset: $path" }
}
Add-Type -AssemblyName System.IO.Compression
$temporary = "$destination.$([guid]::NewGuid()).partial"
try {
$stream = [System.IO.File]::Open($temporary, [System.IO.FileMode]::CreateNew)
$archive = [System.IO.Compression.ZipArchive]::new($stream, [System.IO.Compression.ZipArchiveMode]::Create)
try {
    foreach ($name in $fileNames) {
        $content = [System.IO.File]::ReadAllText((Join-Path $sourceRoot $name)).Replace("`r`n", "`n")
        $entry = $archive.CreateEntry($name, [System.IO.Compression.CompressionLevel]::Optimal)
        $writer = [System.IO.StreamWriter]::new($entry.Open(), [System.Text.UTF8Encoding]::new($false))
        try { $writer.Write($content) } finally { $writer.Dispose() }
    }
    foreach ($name in ($workbenchFiles.Keys | Sort-Object)) {
        $entry = $archive.CreateEntry("workbench/$name", [System.IO.Compression.CompressionLevel]::Optimal)
        $source = [System.IO.File]::OpenRead($workbenchFiles[$name])
        try {
            $target = $entry.Open()
            try { $source.CopyTo($target) } finally { $target.Dispose() }
        } finally { $source.Dispose() }
    }
} finally {
    $archive.Dispose()
    $stream.Dispose()
}
if ([System.IO.File]::Exists($destination)) {
    [System.IO.File]::Replace($temporary, $destination, [System.Management.Automation.Language.NullString]::Value)
} else {
    [System.IO.File]::Move($temporary, $destination)
}
} finally {
    if (Test-Path -LiteralPath $temporary -PathType Leaf) {
        Remove-Item -LiteralPath $temporary
    }
}
$file = Get-Item -LiteralPath $destination
[pscustomobject]@{ Path = $file.FullName; Bytes = $file.Length; SHA256 = (Get-FileHash -LiteralPath $destination -Algorithm SHA256).Hash }

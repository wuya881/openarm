import unittest
from pathlib import Path
from official_webxr_assets import build_assets

class OfficialAssetsTest(unittest.TestCase):
    def test_workbench_bundle_inlines_transport_once(self):
        from official_webxr_assets import workbench_script
        root = Path(__file__).resolve().parent
        source = (root / 'official_workspace.mjs').read_text(encoding='utf8')
        transport = (root / 'workspace_transport.mjs').read_text(encoding='utf8')
        bundle = workbench_script()
        self.assertEqual(bundle.count(transport), 1)
        self.assertIn(source.split("from '/workspace_transport.mjs';", 1)[1], bundle)
        self.assertNotIn("from '/workspace_transport.mjs'", bundle)
        self.assertNotIn("./api/", bundle)
    def test_official_transport_has_challenge_and_reference_visibility_extensions(self):
        root=Path(__file__).resolve().parents[2]/'downloads/openarm-webxr-src/nodes/dora-openarm-webxr/src/dora_openarm_webxr/static'
        assets=build_assets(root)
        self.assertIn('ros_challenge',assets['connection.js'])
        self.assertIn('space_id',assets['ar.js'])
        self.assertIn("addEventListener(\"reset\"",assets['ar.js'])
        self.assertIn('setMessage',assets['instructions.js'])
        self.assertIn('openarm-status',assets['connection.js'])
    def test_unknown_source_fails_closed(self):
        from official_webxr_assets import replace_once
        with self.assertRaises(RuntimeError):replace_once('changed source','expected','replacement')
class OfficialRealModuleTest(unittest.TestCase):
    def test_official_start_reuses_frame_handler_and_defers_offer_until_called(self):
        from official_webxr_assets import official_real_camera_panel, official_real_connection, official_real_module
        root = Path(__file__).resolve().parents[2]/'downloads/openarm-webxr-src/nodes/dora-openarm-webxr/src/dora_openarm_webxr/static'
        ar = official_real_module((root/'ar.js').read_text(encoding='utf8'))
        connection = official_real_connection((root/'connection.js').read_text(encoding='utf8'))
        panel = official_real_camera_panel((root/'panel.js').read_text(encoding='utf8'))
        self.assertIn('export async function startRealXR(session, cameraSource = null)', ar)
        self.assertIn('space_id: workbenchSpace, visibility: session.visibilityState', ar)
        self.assertIn('localSpace.addEventListener("reset"', ar)
        self.assertIn('createCameraPanel(cameraView, null, cameraSource())', ar)
        self.assertIn('source ?? (track ? createVideoSource(track) : null)', panel)
        self.assertNotIn('official_robot_model', ar)
        self.assertNotIn('posePanel', ar)
        self.assertIn('cameraPanel.render(session, panelSpace, frame)', ar)
        self.assertIn('onSessionStart(session);', ar)
        self.assertIn('new URL("./offer", import.meta.url)', ar)
        self.assertNotIn('requestSession', ar)
        self.assertIn('abortSignal?.addEventListener("abort", () => pc.close()', connection)

    def test_unrecognized_official_start_script_is_rejected(self):
        from official_webxr_assets import official_real_module
        with self.assertRaises(RuntimeError):
            official_real_module('if (navigator.xr) { legacy(); }')


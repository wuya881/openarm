"""Checked extensions to official WebXR assets; installed originals stay unchanged."""
from pathlib import Path


def replace_once(text,old,new):
    if text.count(old)!=1: raise RuntimeError('Official asset contract changed: '+old[:70])
    return text.replace(old,new,1)


def workbench_script():
    root=Path(__file__).parent
    source=(root/'official_workspace.mjs').read_text(encoding='utf8')
    source=replace_once(source,"import {WorkspaceLink,frameMessage} from '/workspace_transport.mjs';",'')
    return '// Generated from ros/official_workspace.mjs + workspace_transport.mjs\n'+(root/'workspace_transport.mjs').read_text(encoding='utf8')+'\n'+source


def official_real_module(source):
    """Expose the installed official client for a session opened by the workbench."""
    start = '  function onStart(mode) {'
    if source.count(start) != 1 or source.count('document.getElementById("start").addEventListener') != 1:
        raise RuntimeError('Official WebXR Start contract changed')
    source = source.split(start, 1)[0]
    source = replace_once(source, 'runningSession = session;', 'runningSession = session; workbenchSpace = crypto.randomUUID();')
    source = replace_once(source, 'type: "frame",',
                          'type: "frame", space_id: workbenchSpace, visibility: session.visibilityState,')
    source = replace_once(source, '.then(([viewerSpace, localSpace]) => {',
                          '.then(([viewerSpace, localSpace]) => {\n        localSpace.addEventListener("reset", () => { workbenchSpace = crypto.randomUUID(); });')
    source = replace_once(source, 'if (navigator.xr) {', '''export async function startRealXR(session, cameraSource = null) {
  let workbenchSpace;
  const lifetime = new AbortController();
  session.addEventListener("end", () => lifetime.abort(), { once: true });
  const timeout = setTimeout(() => lifetime.abort(), 12000);
  const stopped = new Promise((_, reject) => {
    lifetime.signal.addEventListener("abort", () => reject(Error("官方 Dora 连接取消或超时")), { once: true });
  });
  const cancelled = () => lifetime.signal.aborted;''')
    source = replace_once(source, 'const sessionReady = connect({ onGathered: hidePreparing }).then((opened) => {', '''const sessionReady = connect({abortSignal: lifetime.signal, signal: async (sdp) => {
    const response = await fetch(new URL("./offer", import.meta.url), {
      method: "POST", headers: {"Content-Type": "application/json"},
      body: JSON.stringify({sdp}), signal: lifetime.signal,
    });
    if (!response.ok) throw Error("官方 Dora 信令失败 HTTP " + response.status);
    return (await response.json()).sdp;
  }}).then((opened) => {
    if (cancelled()) { opened.close(); throw Error("实机会话已退出"); }''')
    source = replace_once(source, 'if (configuration.view === "stereo") {', '''if (cameraSource) {
      const cameraView = { panel: { distance: 1.2, width: 1.16 } };
      cameraPanel = createCameraPanel(cameraView, null, cameraSource());
    } else if (configuration.view === "stereo") {''')
    source = replace_once(source, 'const panelSpace = panel.lock === "head" ? viewerSpace : localSpace;',
                          'const panelSpace = cameraSource || panel.lock === "head" ? viewerSpace : localSpace;')
    return source + '''  try {
    const ready = await Promise.race([sessionReady, stopped]);
    if (cancelled() || !connection) throw Error("官方 Dora 连接已结束");
    if (ready.session.mode !== "immersive-ar") throw Error("官方 Dora 需配置为 immersive-ar");
    onSessionStart(session);
  } catch (error) {
    lifetime.abort();
    cameraPanel?.close();
    throw error;
  } finally {
    clearTimeout(timeout);
  }
}
'''


def official_real_camera_panel(source):
    source = replace_once(source, 'constructor(configuration, track) {', 'constructor(configuration, track, source) {')
    source = replace_once(source, 'this.#source = track ? createVideoSource(track) : null;',
                          'this.#source = source ?? (track ? createVideoSource(track) : null);')
    source = replace_once(source, 'createCameraPanel(configuration, track) {', 'createCameraPanel(configuration, track, source) {')
    return replace_once(source, 'new CameraPanel(configuration, track);', 'new CameraPanel(configuration, track, source);')


def official_real_connection(source):
    source = replace_once(source, 'signal = postOffer, onGathered', 'signal = postOffer, onGathered, abortSignal')
    source = replace_once(source, 'const pc = new RTCPeerConnection(CONFIGURATION);', '''const pc = new RTCPeerConnection({iceServers: []});
  abortSignal?.addEventListener("abort", () => pc.close(), { once: true });''')
    return replace_once(source, '  await pc.setLocalDescription(await pc.createOffer());', '''  void configured.catch(() => {});
  await pc.setLocalDescription(await pc.createOffer());''')


def build_assets(directory):
    assets={name:(Path(directory)/name).read_text(encoding='utf8') for name in ('ar.js','connection.js','instructions.js')}
    connection=assets['connection.js']
    connection=replace_once(connection,'new RTCPeerConnection(CONFIGURATION)','new RTCPeerConnection({iceServers:[]})')
    connection=replace_once(connection,'const handlers = { calibrationResult: null, close: null };','const handlers = { calibrationResult: null, close: null, adapter: null, model: null }; let adapterStatus=null; let rosChallenge=null; let modelState=null;')
    connection=replace_once(connection,'if (payload.type === "configuration") {','if(payload.type === "openarm-model-state"){ modelState={payload,at:performance.now()}; if(handlers.model)handlers.model(payload); } else if(payload.type === "openarm-status"){ rosChallenge=payload.challenge; adapterStatus=payload; if(handlers.adapter)handlers.adapter(payload); } else if (payload.type === "configuration") {')
    connection=replace_once(connection,'configuration: payload.view_configuration,','adapter: true,\n    configuration: payload.view_configuration,')
    connection=replace_once(connection,'{ ...message, sequence }','{ ...message, sequence, ros_challenge: rosChallenge }')
    connection=replace_once(connection,'onCalibrationResult(handler) {','onModelState(handler) { handlers.model=handler; if(modelState)handler({...modelState.payload,age_ms:modelState.payload.age_ms+performance.now()-modelState.at}); },\n    onAdapterStatus(handler) { handlers.adapter=handler; if(adapterStatus)handler(adapterStatus); },\n    onCalibrationResult(handler) {')
    assets['connection.js']=connection
    ar=assets['ar.js']
    ar=replace_once(ar,'import { connect } from "./connection.js";','import { connect } from "./connection.js";\nimport { createRobotModel } from "./official_robot_model.js";')
    ar=replace_once(ar,'let instructionPanel = null;','let instructionPanel = null; let robotModel=null; let adapterMessage=null; let lastDisplay="";')
    ar=replace_once(ar,'// Only a node started with --calibration wants the instructions,','robotModel=createRobotModel({clears:cameraPanel===null});\n    opened.onModelState(message=>robotModel.accept(message));\n    // Only a node started with --calibration wants the instructions,')
    ar=replace_once(ar,'clears: cameraPanel === null,','clears: cameraPanel === null && robotModel === null,')
    ar=replace_once(ar,'if (navigator.xr) {','let adapterSpace=crypto.randomUUID();\nif (navigator.xr) {')
    ar=replace_once(ar,'if (opened.calibration.enabled) {','if (opened.adapter || opened.calibration.enabled) {')
    ar=replace_once(ar,'opened.onCalibrationResult((message) => {','opened.onAdapterStatus((message)=>{ adapterMessage=message; document.getElementById("log").textContent=message.title+" : "+message.lines.join(" / "); });\n    opened.onCalibrationResult((message) => {')
    ar=replace_once(ar,'type: "frame",','type: "frame", space_id: adapterSpace, visibility: session.visibilityState,')
    ar=replace_once(ar,'runningSession = session;','runningSession = session; adapterSpace=crypto.randomUUID();')
    ar=replace_once(ar,'if (instructionPanel) {\n      instructionPanel.attach(gl);','if(robotModel)robotModel.attach(gl);\n    if (instructionPanel) {\n      instructionPanel.attach(gl);')
    ar=replace_once(ar,'.then(([viewerSpace, localSpace]) => {','.then(([viewerSpace, localSpace]) => {\n        localSpace.addEventListener("reset",()=>{adapterSpace=crypto.randomUUID();robotModel?.reset();});')
    ar=replace_once(ar,'// After the camera view, so the text is over the image rather','if(robotModel)robotModel.render(session,localSpace,frame);\n          if(instructionPanel){ const modelText=robotModel?.status() || "模型不可用"; const display=JSON.stringify([adapterMessage,modelText]); if(display!==lastDisplay){lastDisplay=display;const m=adapterMessage||{title:"等待ROS状态",lines:[]};instructionPanel.setMessage({...m,lines:[modelText,...m.lines.slice(0,2)]});} }\n          // After the camera view, so the text is over the image rather')
    ar=replace_once(ar,'function onSessionEnd(event) {','function onSessionEnd(event) {\n    robotModel?.close();')
    assets['ar.js']=ar
    panel=assets['instructions.js']
    panel=replace_once(panel,'#result = null;\n  #clears','#result = null;\n  #adapterMessage = null;\n  #clears')
    panel=replace_once(panel,'setResult(result) {','setMessage(message) { this.#adapterMessage=message; this.#stale=true; }\n  setResult(result) {')
    panel=replace_once(panel,'#text() {','#text() {\n    if(this.#adapterMessage)return this.#adapterMessage;')
    assets['instructions.js']=panel
    for name in ('official_robot_model.js','official_robot_model.json','official_workspace.mjs','workspace_transport.mjs'):
        assets[name]=(Path(__file__).parent/name).read_text(encoding='utf8')
    return assets

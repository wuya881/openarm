const button = document.querySelector('#voice-hold');
const status = document.querySelector('#voice-status');
const mimeTypes = ['audio/webm;codecs=opus', 'audio/ogg;codecs=opus', 'audio/mp4'];
const commandLabels = { pour_water: '倒水', sort_items: '开始分拣' };
let active;
const inPreview = () => document.body.dataset.workspace === 'auto';
window.addEventListener('workspace-change', () => {
  if (!inPreview()) {
    cancel('已退出语音预览。');
    window.speechSynthesis?.cancel();
  } else if (!button.disabled) show('等待说话');
});

function show(message, error = false) {
  status.textContent = message;
  status.dataset.error = String(error);
}

function releaseMicrophone(recording) {
  clearTimeout(recording.timer);
  if (recording.recorder?.state === 'recording') recording.recorder.stop();
  recording.stream?.getTracks().forEach((track) => track.stop());
  button.textContent = '按住说话';
  button.dataset.listening = 'false';
}

function cancel(message, error = false) {
  if (!active) return;
  const recording = active;
  active = undefined;
  recording.request?.abort();
  releaseMicrophone(recording);
  button.disabled = false;
  show(message, error);
}

async function recognize(recording) {
  if (active !== recording) return;
  const audio = new Blob(recording.chunks, { type: recording.recorder.mimeType || recording.mimeType });
  if (!audio.size) {
    cancel('录音太短，请按住按钮说完再松开。', true);
    return;
  }
  try {
    recording.request = new AbortController();
    const response = await fetch('/voice/recognize', { method: 'POST', body: audio, signal: recording.request.signal });
    const result = await response.json();
    if (active !== recording) return;
    if (!response.ok) throw new Error(result.error || '语音服务暂时不可用，请重试。');
    const label = commandLabels[result.command];
    if (label) {
      const match = result.matched_version;
      show(`已识别「${label}」，` + (match ? '匹配版本 ' + match.slice(0, 8) : '未选择模型') + '。仅预览，机械臂未执行。');
      if (match) window.dispatchEvent(new CustomEvent('model-match', {detail: result}));
      if (document.querySelector('#voice-speak').checked && window.speechSynthesis) {
        const speech = new SpeechSynthesisUtterance(label + (match ? '，已匹配模型，仅预览。' : '，未选择模型。'));
        speech.lang = 'zh-CN';
        window.speechSynthesis.speak(speech);
      }
    }
    else if (result.transcript) show(`听到「${result.transcript}」。请说「倒水」或「开始分拣」。`, true);
    else show('没听清，请再说一遍。', true);
  } catch (error) {
    if (active === recording) show(error instanceof TypeError ? '连接语音服务失败，请重试。' : error.message, true);
  } finally {
    if (active === recording) {
      active = undefined;
      button.disabled = false;
    }
  }
}

function finish() {
  if (!active || button.disabled) return;
  if (!active.recorder) {
    cancel('允许麦克风后，请重新按住说话。');
    return;
  }
  button.disabled = true;
  show('正在识别…');
  releaseMicrophone(active);
}

async function start(input, mimeType) {
  if (!inPreview() || active || button.disabled) return;
  const recording = { input, mimeType, chunks: [] };
  active = recording;
  show('正在打开麦克风…');
  try {
    const stream = await navigator.mediaDevices.getUserMedia({ audio: true });
    if (active !== recording) {
      stream.getTracks().forEach((track) => track.stop());
      return;
    }
    recording.stream = stream;
    const recorder = new MediaRecorder(stream, { mimeType });
    recording.recorder = recorder;
    recorder.addEventListener('dataavailable', (event) => recording.chunks.push(event.data));
    recorder.addEventListener('stop', () => recognize(recording), { once: true });
    recorder.addEventListener('error', () => {
      if (active === recording) cancel('录音失败，请重试。', true);
    }, { once: true });
    recorder.start();
    recording.timer = setTimeout(finish, 6000);
    button.textContent = '正在听…';
    button.dataset.listening = 'true';
    show('正在录音，说完松开。');
  } catch (error) {
    if (active === recording) cancel(error.name === 'NotAllowedError'
      ? '请在浏览器的站点权限里允许使用麦克风。' : '无法打开麦克风，请检查设备后重试。', true);
  }
}

async function setup() {
  if (!navigator.mediaDevices?.getUserMedia || typeof MediaRecorder === 'undefined') {
    show('麦克风不可用，请用 HTTPS 工作台地址打开网页。', true);
    return;
  }
  const mimeType = mimeTypes.find((type) => MediaRecorder.isTypeSupported(type));
  if (!mimeType) {
    show('当前浏览器无法使用工作台录音。', true);
    return;
  }
  try {
    const response = await fetch('/voice/status');
    if (!response.ok) throw new Error();
    if (!(await response.json()).ready) {
      show('Ubuntu 语音服务未配置。', true);
      return;
    }
  } catch {
    show('无法连接语音服务，请刷新网页重试。', true);
    return;
  }
  button.addEventListener('pointerdown', (event) => {
    if (!event.isPrimary || event.button !== 0) return;
    button.setPointerCapture(event.pointerId);
    start(event.pointerId, mimeType);
  });
  button.addEventListener('pointerup', (event) => {
    if (active?.input === event.pointerId) finish();
  });
  for (const type of ['pointercancel', 'lostpointercapture']) {
    button.addEventListener(type, (event) => {
      if (active?.input === event.pointerId && !button.disabled) cancel('录音已取消。');
    });
  }
  button.addEventListener('contextmenu', (event) => event.preventDefault());
  button.addEventListener('keydown', (event) => {
    if (![' ', 'Enter'].includes(event.key)) return;
    event.preventDefault();
    if (!event.repeat) start(event.key, mimeType);
  });
  button.addEventListener('keyup', (event) => {
    if (active?.input === event.key) finish();
    if ([' ', 'Enter'].includes(event.key)) event.preventDefault();
  });
  button.addEventListener('click', (event) => {
    if (event.detail !== 0) return;
    if (active?.input === 'click') finish();
    else start('click', mimeType);
  });
  button.addEventListener('blur', () => {
    if (active && !button.disabled) cancel('录音已取消。');
  });
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) cancel('录音已取消。');
  });
  window.addEventListener('pagehide', () => cancel('录音已取消。'));
  button.disabled = false;
  show('等待说话');
}

setup();

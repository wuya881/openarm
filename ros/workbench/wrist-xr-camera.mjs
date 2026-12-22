const STALE_MS = 750;
const FRAME_INTERVAL_MS = 150;
const RETRY_MS = 120;
const cameras = [
  {id: 'head', label: '头部', x: 0, y: 0, width: 1024, height: 464},
  {id: 'left-wrist', label: '左腕', x: 0, y: 464, width: 512, height: 304},
  {id: 'right-wrist', label: '右腕', x: 512, y: 464, width: 512, height: 304},
];

async function fetchCamera(id, signal) {
  const response = await fetch('/camera/' + id + '.jpg?xr=1', {cache: 'no-store', signal});
  if (!response.ok || !response.headers.get('Content-Type')?.startsWith('image/jpeg')) {
    throw Error('相机帧不可用');
  }
  return createImageBitmap(await response.blob());
}

export function createXrCameraFeed({
  canvas = document.createElement('canvas'), now = () => performance.now(), fetchFrame = fetchCamera,
} = {}) {
  canvas.width = 1024;
  canvas.height = 768;
  const context = canvas.getContext('2d');
  const start = now();
  let closed = false;
  let revision = 0;
  const tiles = cameras.map((camera, index) => ({
    ...camera, next: start + 50 * index, lastFrame: start, request: null, status: null, failures: 0,
  }));

  function paint(tile, status, bitmap) {
    if (!bitmap && tile.status === status) return;
    tile.status = status;
    context.fillStyle = '#122620';
    context.fillRect(tile.x, tile.y, tile.width, tile.height);
    const header = 40;
    context.fillStyle = '#f3fff9';
    context.font = '26px sans-serif';
    context.textAlign = 'center';
    context.fillText(tile.label + '相机', tile.x + tile.width / 2, tile.y + 31);
    if (bitmap) {
      const scale = Math.min(tile.width / bitmap.width, (tile.height - header) / bitmap.height);
      const width = bitmap.width * scale;
      const height = bitmap.height * scale;
      context.drawImage(bitmap, tile.x + (tile.width - width) / 2,
        tile.y + header + (tile.height - header - height) / 2, width, height);
    } else {
      context.fillText(status, tile.x + tile.width / 2, tile.y + tile.height / 2 + header / 2);
    }
    revision++;
  }

  async function refresh(tile, at) {
    const request = new AbortController();
    tile.request = request;
    tile.next = at + FRAME_INTERVAL_MS;
    const timeout = setTimeout(() => request.abort(), STALE_MS);
    let bitmap;
    try {
      bitmap = await fetchFrame(tile.id, request.signal);
      if (closed || request.signal.aborted || now() - at >= STALE_MS) return;
      paint(tile, 'live', bitmap);
      tile.failures = 0;
      tile.lastFrame = at;
    } catch {
      tile.next = now() + RETRY_MS * 2 ** Math.min(tile.failures++, 3);
    } finally {
      clearTimeout(timeout);
      tile.request = null;
      bitmap?.close();
    }
  }

  for (const tile of tiles) paint(tile, '等待' + tile.label + '画面');
  return {
    canvas,
    update() {
      if (closed) return revision;
      const at = now();
      for (const tile of tiles) {
        if (at - tile.lastFrame >= STALE_MS) paint(tile, tile.label + '画面中断');
        if (!tile.request && at >= tile.next) void refresh(tile, at);
      }
      return revision;
    },
    close() {
      closed = true;
      for (const tile of tiles) tile.request?.abort();
    },
  };
}

export function createXrCameraPanelSource() {
  const feed = createXrCameraFeed();
  let uploaded = 0;
  return {
    upload(gl, texture) {
      const revision = feed.update();
      if (revision === uploaded) return null;
      gl.bindTexture(gl.TEXTURE_2D, texture);
      gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, feed.canvas);
      uploaded = revision;
      return {width: feed.canvas.width, height: feed.canvas.height};
    },
    close: feed.close,
  };
}

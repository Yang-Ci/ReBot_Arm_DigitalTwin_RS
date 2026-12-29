// Orthographic preview of a single measured point cloud, in a local frame.
// No robot model, control transport, guessed joint values or synthetic surfaces.
window.createLocalTableView = function (canvas) {
  const ctx = canvas.getContext('2d');
  const presets = { angle: [-24, 43], top: [0, 90], side: [0, 5] };
  let yaw = -24, pitch = 43, data, count, centre, drag, frame;
  let zoom = 1, offsetX = 0, offsetY = 0;
  function schedule() {
    if (!frame && data) frame = requestAnimationFrame(draw);
  }
  function view(a, b) {
    yaw = a % 360;
    pitch = Math.max(0, Math.min(90, b));
    schedule();
  }
  function preset(key) {
    zoom = 1;
    offsetX = offsetY = 0;
    view(...presets[key]);
  }
  function zoomAt(factor, x, y) {
    const next = Math.max(1, Math.min(4, zoom*factor));
    const adjust = (offset, cursor) => Math.min((next-1)/2,
      Math.max((1-next)/2, cursor + (offset-cursor)*next/zoom));
    offsetX = adjust(offsetX, x);
    offsetY = adjust(offsetY, y);
    zoom = next;
    schedule();
  }
  function draw() {
    frame = 0;
    if (!data || !canvas.clientWidth) return;
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const w = canvas.width = Math.round(canvas.clientWidth*dpr);
    const h = canvas.height = Math.round(canvas.clientHeight*dpr);
    const a = yaw*Math.PI/180, b = pitch*Math.PI/180;
    const ca = Math.cos(a), sa = Math.sin(a), cb = Math.cos(b), sb = Math.sin(b);
    const image = ctx.createImageData(w, h);
    const buffer = new Float32Array(w*h).fill(-Infinity);
    const side = centre.width*Math.abs(ca)+centre.depth*Math.abs(sa);
    const length = centre.width*Math.abs(sa)+centre.depth*Math.abs(ca);
    const scale = .94*zoom*Math.min(w/side, h/(length*sb + centre.height*cb));
    const radius = Math.max(1, Math.min(6, Math.round(scale*1.6)));
    for (let i = 0; i < count; ++i) {
      const j = i*9;
      const x = data.getInt16(j, true)-centre.x;
      const y = data.getInt16(j+2, true)-centre.y;
      const z = data.getInt16(j+4, true)-centre.z;
      const forward = x*sa + y*ca;
      const u = Math.round(w*(.5+offsetX) + scale*(x*ca-y*sa));
      const v = Math.round(h*(.5+offsetY) - scale*(forward*sb+z*cb));
      const depth = z*sb-forward*cb;
      for (let row = Math.max(0, v-radius); row <= Math.min(h-1, v+radius); row++) {
        for (let col = Math.max(0, u-radius); col <= Math.min(w-1, u+radius); col++) {
          const offset = row*w+col;
          if (depth <= buffer[offset]) continue;
          buffer[offset] = depth;
          for (let k = 0; k < 3; k++) image.data[4*offset+k] = data.getUint8(j+6+k);
          image.data[4*offset+3] = 255;
        }
      }
    }
    ctx.putImageData(image, 0, 0);
    ctx.fillStyle = getComputedStyle(canvas).color;
    ctx.font = Math.round(11*dpr) + 'px system-ui';
    const x = 12*dpr, y = h-11*dpr;
    const mm = [100, 50, 20, 10].find(length => length*scale <= .4*w) || 5;
    ctx.fillRect(x, y, mm*scale, 1.5*dpr);
    ctx.fillText(mm + ' mm', x, y-5*dpr);
  }
  function update(cloud) {
    if (!cloud) {
      data = drag = null;
      ctx.clearRect(0, 0, canvas.width, canvas.height);
      return;
    }
    count = cloud.count;
    if (cloud.format !== 'xyz16le-rgb8-mm' || !Number.isInteger(count) || count < 1 ||
        count > 76800 || cloud.data.length !== 12*count) throw new Error('depth_frame');
    const bytes = Uint8Array.from(atob(cloud.data), ch => ch.charCodeAt(0));
    if (bytes.byteLength !== 9*count) throw new Error('depth_frame');
    data = new DataView(bytes.buffer);
    const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
    for (let i = 0; i < count; ++i) {
      for (let k = 0; k < 3; k++) {
        const v = data.getInt16(i*9 + k*2, true);
        lo[k] = Math.min(lo[k], v);
        hi[k] = Math.max(hi[k], v);
      }
    }
    const [x, y, z] = lo.map((v, i) => (v+hi[i])/2);
    centre = { x, y, z, width: Math.max(100, hi[0]-lo[0]), depth: Math.max(100, hi[1]-lo[1]),
      height: Math.max(20, hi[2]-lo[2]) };
    schedule();
  }
  canvas.addEventListener('pointerdown', event => {
    if (!event.isPrimary || event.button !== 0 || !data) return;
    canvas.setPointerCapture(event.pointerId);
    drag = { id: event.pointerId, x: event.clientX, y: event.clientY, yaw, pitch };
  });
  canvas.addEventListener('pointermove', event => {
    if (drag?.id === event.pointerId) {
      view(drag.yaw + (event.clientX-drag.x)*.5, drag.pitch + (event.clientY-drag.y)*.4);
    }
  });
  canvas.addEventListener('lostpointercapture', () => { drag = null; });
  canvas.addEventListener('wheel', event => {
    if (!data || !canvas.closest('dialog[open]') || event.ctrlKey) return;
    event.preventDefault();
    const box = canvas.getBoundingClientRect();
    zoomAt(1.15**-Math.sign(event.deltaY), (event.clientX-box.left)/box.width-.5,
      (event.clientY-box.top)/box.height-.5);
  }, { passive: false });
  canvas.addEventListener('keydown', event => {
    if (!data || event.altKey || event.ctrlKey || event.metaKey) return;
    if (event.key === 'ArrowRight') view(yaw+5, pitch);
    else if (event.key === 'ArrowLeft') view(yaw-5, pitch);
    else if (event.key === 'ArrowUp') view(yaw, pitch+5);
    else if (event.key === 'ArrowDown') view(yaw, pitch-5);
    else if (event.key === '+' || event.key === '=') zoomAt(1.2, 0, 0);
    else if (event.key === '-') zoomAt(1/1.2, 0, 0);
    else return;
    event.preventDefault();
    event.stopPropagation();
  });
  new ResizeObserver(schedule).observe(canvas);
  return { update, preset };
};

// The caller has checked that every view is already in the same base frame.
// Keep one original XYZ + RGB record per 4 mm voxel. Pixel adjacency and
// fitted solids belong to an individual camera view and cannot be combined.
window.combineTableClouds = function (clouds) {
  if (!Array.isArray(clouds) || !clouds.length || clouds.length > 5) throw new Error('depth_frame');
  const format = 'xyz16le-rgb8-mm';
  const seen = new Set();
  const records = [];
  for (const cloud of clouds) {
    if (cloud?.format !== format || !Number.isInteger(cloud.count) || cloud.count < 1 ||
        cloud.count > 19200 || typeof cloud.data !== 'string' || cloud.data.length !== 12*cloud.count) {
      throw new Error('depth_frame');
    }
    let binary;
    try { binary = atob(cloud.data); } catch { throw new Error('depth_frame'); }
    if (binary.length !== 9*cloud.count) throw new Error('depth_frame');
    const bytes = new DataView(Uint8Array.from(binary, c => c.charCodeAt(0)).buffer);
    for (let i = 0; i < cloud.count; ++i) {
      // Dropping two bits leaves 14 signed bits per axis, exact in a JS number.
      const x = bytes.getInt16(i*9, true) >> 2;
      const y = bytes.getInt16(i*9+2, true) >> 2;
      const z = bytes.getInt16(i*9+4, true) >> 2;
      const key = (x*16384+y)*16384+z;
      if (seen.has(key)) continue;
      seen.add(key);
      // Each nine-byte record occupies exactly twelve base64 characters.
      records.push(cloud.data.slice(i*12, i*12+12));
    }
  }
  const count = Math.min(records.length, 76800);
  const stride = records.length/count;
  const sampled = count === records.length ? records :
    Array.from({ length: count }, (_, i) => records[Math.floor((i+.5)*stride)]);
  return { format, count, data: sampled.join('') };
};

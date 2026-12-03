'use strict';

const { execFile } = require('child_process');
const path = require('path');

// One owner at a time: K19 replies on the exclusive local UDP 20001 port.
function createCameraBridge(options = {}) {
  const script = options.script || process.env.K19_CONTROL_SCRIPT || path.join(__dirname, 'k19', 'control.py');
  const host = options.host || process.env.K19_CAMERA_HOST || '192.168.33.1';
  const run = options.run || ((action) => new Promise((resolve, reject) => {
    execFile('python3', [script, action, '--host', host], { timeout: 10000, maxBuffer: 16384 }, (err, stdout, stderr) => {
      if (err) {
        const error = new Error((stderr || '').trim() || err.message);
        error.unknown = action === 'capture' && (err.code === 2 || err.killed || err.signal != null);
        reject(error);
        return;
      }
      try { resolve(JSON.parse(stdout)); } catch (_) {
        const error = new Error('相机返回的数据无法解析');
        error.unknown = action === 'capture';
        reject(error);
      }
    });
  }));
  let busy = false;
  const attempts = new Map();
  async function request(action, id) {
    if (action !== 'status' && action !== 'capture') return { status: 404, body: { error: '未知操作' } };
    if (action === 'capture' && (typeof id !== 'string' || !/^[a-zA-Z0-9-]{16,100}$/.test(id))) {
      return { status: 400, body: { error: '缺少有效拍摄编号' } };
    }
    if (action === 'capture' && attempts.has(id)) return attempts.get(id);
    if (busy) return { status: 409, body: { error: '相机正忙，请稍后再试' } };
    busy = true;
    const operation = (async () => {
      try { return { status: 200, body: { ok: true, result: await run(action) } }; }
      catch (error) { return { status: error.unknown ? 502 : 503,
        body: { ok: false, unknown: Boolean(error.unknown), error: error.message } }; }
      finally { busy = false; }
    })();
    if (action === 'capture') {
      attempts.set(id, operation);
      if (attempts.size > 1000) attempts.delete(attempts.keys().next().value);
    }
    return operation;
  }
  return { request };
}

module.exports = { createCameraBridge };

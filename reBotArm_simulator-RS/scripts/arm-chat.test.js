'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const source = fs.readFileSync(path.join(__dirname, '../public/js/rebot-arm-chat.js'), 'utf8');
const probe = '/api/llm/hardware-intent';
const proxy = '/api/llm/hardware-chat';
const config = '/api/mcp/config';
const direct = 'http://127.0.0.1:8082/hardware-chat';
const response = (status, data) => ({ status, ok: status === 200, json: async () => data });

function openChat({ host = 'localhost', agent = 'http://localhost:8082', web = 404, reply, local } = {}) {
  const requests = [];
  const ui = { started: true, updateComposer() {} };
  const window = {
    addEventListener() {}, setInterval() {}, reBotRos: { addEventListener() {} },
    rebotI18n: { t: key => key },
    ReBotArmCommands: { read: () => null, spokenCommand: () => false }
  };
  const document = { addEventListener() {}, getElementById: () => ({ addEventListener() {}, dataset: {} }) };
  async function fetch(url, options) {
    requests.push({ url, options });
    if (url === probe) return response(200, { local_qwen: true });
    if (url === proxy) return response(web, reply);
    if (url === config) return response(200, { textAgentUrl: agent });
    if (url === direct) return local ? local(options) : response(200, { ok: true, text: '你好！' });
    throw Error('Unexpected URL ' + url);
  }
  vm.runInNewContext(source, {
    window, document, fetch, location: { hostname: host }, URL, AbortController,
    MutationObserver: class { observe() {} }
  });
  const chat = window.createArmChat(ui);
  chat.open();
  return { chat, ui, requests, urls: () => requests.map(r => r.url) };
}

test('local greeting through an older web server reaches only the text endpoint, with per-session history', async () => {
  const { chat, requests, urls } = openChat();
  assert.equal((await chat.handle('你好')).discussion, '你好！');
  assert.deepEqual(urls(), [probe, proxy, config, direct]);
  const { options } = requests.at(-1);
  assert.equal(options.redirect, 'error');
  assert.equal(options.credentials, 'omit');
  assert.deepEqual(JSON.parse(options.body), { text: '你好', history: [] });
  await chat.handle('记得我吗？');
  assert.deepEqual(urls(), [probe, proxy, config, direct, direct]);
  assert.deepEqual(JSON.parse(requests.at(-1).options.body).history, [{ user: '你好', assistant: '你好！' }]);
  chat.close();
  chat.open();
  await chat.handle('早上好');
  assert.deepEqual(urls().slice(-4), [probe, proxy, config, direct]);
  assert.deepEqual(JSON.parse(requests.at(-1).options.body).history, []);
});

test('remote pages and non-loopback agent settings never receive a direct request', async () => {
  for (const host of ['robot.test', '192.168.1.2']) {
    const { chat, urls } = openChat({ host });
    assert.equal((await chat.handle('你好')).error, 'armChat.updateWeb');
    assert.deepEqual(urls(), [probe, proxy]);
  }
  for (const agent of ['https://example.org', 'http://localhost.example.org', 'file:///tmp/chat', 'bad URL']) {
    const { chat, urls } = openChat({ agent });
    assert.equal((await chat.handle('你好')).error, 'armChat.updateWeb');
    assert.deepEqual(urls(), [probe, proxy, config]);
  }
});

test('an existing chat endpoint never triggers a second request, including failures and missing agent support', async () => {
  for (const [web, reply, expected] of [
    [200, { ok: true, text: '打开夹爪', preview: { goal: {} } }, '打开夹爪'],
    [200, { ok: false, code: 'agent_outdated' }, 'armChat.updateAgent'],
    [200, { ok: false }, 'armChat.noReply'],
    [500, null, 'armChat.noReply'],
    [504, null, 'armChat.noReply']
  ]) {
    const { chat, urls } = openChat({ web, reply });
    const message = await chat.handle('你好');
    assert.equal(message.discussion || message.error, expected);
    assert.equal(message.preview, undefined);
    assert.deepEqual(urls(), [probe, proxy]);
  }
});

test('a missing local agent route identifies the outdated agent and never calls /chat', async () => {
  const { chat, urls } = openChat({ local: () => response(404) });
  assert.equal((await chat.handle('你好')).error, 'armChat.updateAgent');
  assert.deepEqual(urls(), [probe, proxy, config, direct]);
});

test('stop reply also cancels a direct local request without recording it', async () => {
  let ready;
  const started = new Promise(resolve => { ready = resolve; });
  let first = true;
  const { ui, chat, requests } = openChat({ local: ({ signal }) => {
    if (!first) return response(200, { ok: true, text: '你好！' });
    first = false;
    ready();
    return new Promise((_, reject) => signal.addEventListener('abort', () => reject(signal.reason)));
  } });
  const pending = chat.handle('取消这条回复');
  await started;
  ui.talking.abort();
  assert.equal((await pending).text, 'armChat.cancelReply');
  assert.equal((await chat.handle('你好')).discussion, '你好！');
  assert.deepEqual(JSON.parse(requests.at(-1).options.body).history, []);
});

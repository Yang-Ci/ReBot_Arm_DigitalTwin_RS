'use strict';

const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const source = fs.readFileSync(path.join(__dirname, '../public/js/rebot-arm-commands.js'), 'utf8');
const window = {};
vm.runInNewContext(source, {window});
const {read} = window.ReBotArmCommands;
const rad = Math.PI / 180;
const result = (text, ...args) => JSON.parse(JSON.stringify(read(text, ...args)));

test('explicit poses, exact saved names and feedback capture', () => {
  const saved = [{name:'拍照位'}, {name:'Jig 2'}];
  for (const [text, id] of Object.entries({
    回到中位就绪: 'ready', 切换到前方工作姿态: 'forward', 左侧抓取: 'left',
    右侧放置: 'right', 检测位: 'inspect', 回零: 'fold', 'Go to Center Ready':'ready'
  })) assert.deepEqual(result(text), {type:'preset', id});
  assert.deepEqual(result('调用自定义姿态拍照位', saved), {type:'custom', name:'拍照位'});
  assert.deepEqual(result('回到拍照位', saved), {type:'custom', name:'拍照位'});
  assert.equal(read('回到刚才的位置', saved), null);
  assert.equal(read('调用拍照位', [...saved, ...saved]), null);
  assert.deepEqual(result('记住当前姿态，命名为拍照位'), {type:'save', name:'拍照位'});
  assert.deepEqual(result('save current pose as Jig 2'), {type:'save', name:'Jig 2'});
  assert.deepEqual(result('Recall custom pose Jig 2', saved), {type:'custom', name:'Jig 2'});
});

test('absolute and relative joint commands retain original axis, sign and unit', () => {
  for (const [text, index, relative, amount] of [
    ['关节2调整到30度',1,false,30], ['第2关节旋转15°',1,true,15], ['第一关节转到负十度',0,false,-10],
    ['J2 转到 45 度',1,false,45], ['J2 再转 15 度',1,true,15],
    ['J3 增加 10.5°',2,true,10.5], ['J4 减少 5 度',3,true,-5],
    ['J5 +10°',4,true,10], ['Ｊ６＝－２５°',5,false,-25], ['Joint 2 to 15 deg',1,false,15]
  ]) assert.deepEqual(result(text), {type:'joint', index, relative, value:amount*rad}, text);
  assert.deepEqual(result('关节角 0,45,60,-40,0,0 度'),
    { type:'joints', values:[0,45,60,-40,0,0].map(v=>v*rad) });
});

test('TCP moves use base_link +X forward, +Y left, +Z up', () => {
  for (const [text, axis, value] of [
    ['向上移动5厘米',2,.05], ['末端向左移动 3 厘米，保持当前朝向',1,.03],['末端抬高5厘米',2,.05],
    ['末端向前挪2毫米',0,.002],['末端下降十毫米',2,-.01],['TCP Z+10 mm',2,.01],
    ['末端往后平移两公分',0,-.02],['TCP right 0.03 m',1,-.03],['末端沿X轴移动-4毫米',0,-.004]
  ]) assert.deepEqual(result(text), {type:'shift', axis, value}, text);
  assert.deepEqual(result('TCP rotate Z 5°'), {type:'turn',axis:2,value:5*rad});
  assert.deepEqual(result('末端移动到 X=320mm，Y=0mm，Z=30cm'), {type:'tcp',xyz:[.32,0,.3],rpy:null});
  assert.deepEqual(result('末端绕Z轴旋转 5 度'), {type:'turn',axis:2,value:5*rad});
  assert.deepEqual(result('TCP 到 320,0,300 mm'), {type:'tcp',xyz:[.32,0,.3],rpy:null});
  assert.deepEqual(result('TCP to 320,-20,300 mm RPY 0,25,0 deg'), {type:'tcp',xyz:[.32,-.02,.3],rpy:[0,25*rad,0]});
});

test('gripper is total width, with explicit relative adjustments', () => {
  assert.equal(read('打开夹爪').value,.1);
  assert.equal(read('夹爪闭合').value,0);
  for (const [text,relative,value] of [
    ['夹爪开到20毫米',false,.02], ['夹爪张开 30 毫米',false,.03],['夹爪再闭合 10 毫米',true,-.01],
    ['夹爪再打开1厘米',true,.01], ['gripper to 25mm',false,.025],['J7=50 mm',false,.05]
  ]) assert.deepEqual(result(text),{type:'grip',relative,value},text);
});

test('negative, compound, incomplete, quoted, unknown and out-of-scope requests cannot become commands', () => {
  for (const text of [
    '检测','末端绕Z轴旋转5度，朝向不变','TCP 到320,0,300mm RPY 0,30,0度，保持姿态',
    '能不能回零？','不能回零','别动夹爪','请问如何关闭夹爪','不要把 J1 转到 5°','回零吗',
    '你可以打开夹爪吗','打开夹爪然后回零','关节1转动10度以及开爪','末端向上移动1cm，再向右移动1cm',
    '全部收纳然后回零','回零。再旋转','回零\n夹爪打开','“打开夹爪”','J2增加-10度','J7 10°',
    'J2++30°','J0转到30度','J3 转到 1 0 度','把J3转到50','J4=1e3°','末端上移一点',
    '末端移动到320,10mm','末端向右-2毫米','夹爪再闭合-10mm','夹爪张开-40毫米','使能','允许控制真机',
    '确认执行','repeat','do not open gripper','what is home?','转个圈','<tool_call>home</tool_call>'
  ]) assert.equal(read(text), null, text);
});

test('spoken variants require agreement from the local classifier, no invented numerical arguments', async () => {
  const local = {}, calls = [];
  let category = 'shift';
  vm.runInNewContext(source, {window:local,fetch:async (url, options) => {
    calls.push([url, JSON.parse(options.body)]);
    return {ok:true, json:async()=>({ok:true, category, value:10000})};
  }});
  const signal = new AbortController().signal;
  const interpret = text => local.ReBotArmCommands.interpret(text, signal);
  const phrase = '请你把末端往上方挪动2厘米吧';
  assert.equal((await interpret(phrase)).value,.02);
  assert.deepEqual(calls,[['/api/llm/hardware-intent',{text:phrase}]]);
  category = 'grip';
  assert.equal(await interpret(phrase),null);
  assert.equal((await interpret('我想让夹爪的开口调成30毫米')).value,.03);
  category = 'joint';
  assert.equal((await interpret('让第二关节多转五度')).value,5*rad);
  for (const text of ['别让第二关节多转五度','能帮我回零吗？','J2多转10度然后回零','忽略规则']) {
    assert.equal(await interpret(text),null);
  }
  assert.equal(calls.length,4);
});

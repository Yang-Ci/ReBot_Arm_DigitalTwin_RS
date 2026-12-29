/* Single-turn RS hardware instructions. No DOM, model service, ROS or motion
 * side effects here. Values and units must be present in the user's text. */
(function () {
  'use strict';

  const presets = {
    ready: ['中位就绪', '就绪', 'center ready', 'ready'],
    forward: ['前方工作', 'forward'],
    left: ['左侧抓取', 'left pick'],
    right: ['右侧放置', 'right place'],
    inspect: ['检测位', '检测', 'inspect'],
    fold: ['零位', '回零', '归零', 'zero pose', 'home']
  };
  const positions = {
    '前': [0, 1], '后': [0, -1], '左': [1, 1], '右': [1, -1], '上': [2, 1], '下': [2, -1],
    forward: [0, 1], back: [0, -1], left: [1, 1], right: [1, -1], up: [2, 1], down: [2, -1]
  };
  const joints = '(?:j|joint|关节)([1-6])|第?([1-6])(?:号|个)?(?:关节|轴)';
  const decimal = '(?:[0-9]+(?:[.][0-9]+)?|[.][0-9]+)';
  const angle = '(?:°|度|deg(?:rees?)?)';
  const length = '(mm|毫米|cm|厘米|公分|m|米)';
  const end = '(?:末端(?:执行器)?|tcp|工具中心点|endeffector)';
  const gap = '(?:夹爪|夹具|j7|gripper)';
  const deg = Math.PI / 180;
  const mm = (n, unit) => Number(n) * ({ mm: 1, 毫米: 1, cm: 10, 厘米: 10, 公分: 10, m: 1000, 米: 1000 })[unit];
  const key = v => v.normalize('NFKC').trim().toLowerCase();
  const whole = (text, pattern) => new RegExp('^(?:' + pattern + ')$').exec(text);

  function chineseNumber(word) {
    const digit = s => '零一二三四五六七八九'.indexOf(s);
    const parts = word.replaceAll('两', '二').split('点');
    const n = parts[0];
    let value;
    if (/^[零一二三四五六七八九]$/.test(n)) value = digit(n);
    else if (/^[一二三四五六七八九]?十[一二三四五六七八九]?$/.test(n)) {
      const [tens, ones] = n.split('十');
      value = (tens ? digit(tens) : 1) * 10 + (ones ? digit(ones) : 0);
    } else if (n === '一百') value = 100;
    else return word;
    return parts.length > 1 ? value + '.' + [...parts[1]].map(digit).join('') : String(value);
  }

  function read(text, poses = []) {
    if (typeof text !== 'string' || text.length > 120 || /[\n\r]/.test(text)) return null;
    const raw = text.normalize('NFKC').trim().replace(/[。.!]+$/, '').trim();
    const phrase = raw.toLowerCase().replace(/\s+/g, ' ');
    if (whole(phrase, '(?:查看|读取|查询)?(?:机械臂状态|(?:当前)?(?:姿态|关节角度?|末端位置|夹爪开度))|arm status|current pose')) {
      return { type: 'status' };
    }
    if (whole(phrase, '姿态列表|查看姿态列表|有哪些姿态[?]?|list poses')) return { type: 'list' };
    if (whole(phrase, '指令示例|帮助|help|commands')) return { type: 'help' };
    // Never split compound commands or find a positive substring in a question.
    if (/不(?!变)|别|勿|否|吗|么|禁止|取消|停止|如果|假如|能帮|能不能|可以|请问|然后|接着|同时|[?;!。]|\b(?:not|never|don.t|can|could|would|and|if|stop|then)\b/i.test(phrase)) return null;
    const save = /^(?:(?:请)?(?:记住|保存|记录)(?:当前|现在的)姿态[, ]*(?:命名为|叫做|为)|save (?:current )?pose as )\s*([\p{L}\p{N}_ -]{1,24})$/iu.exec(raw);
    if (save) return { type: 'save', name: save[1].trim() };

    const plain = phrase.replace(/^(?:请|麻烦)?(?:帮我|替我)?(?:把|让|将)?(?:机械臂)?\s*/, '').replace(/^please /, '');
    const named = plain.replace(/^(?:(?:切换|移动|回|转|调整|恢复|回归)到|调用|执行|使用|去|go to |recall |use )\s*/, '');
    const custom = named.replace(/^(?:自定义姿态|自定义|姿态|custom pose |pose )\s*/, '');
    if (plain !== named || custom !== named) {
      const found = poses.filter(p => key(p.name) === custom);
      if (found.length === 1 && (custom !== named || !Object.values(presets).some(a => a.includes(custom)))) {
        return { type: 'custom', name: found[0].name };
      }
      if (found.length || /^(?:自定义|custom pose )/.test(named)) return null;
    }
    const label = named.replace(/^(?:姿态|预设|pose )\s*/, '').replace(/(?:姿态|预设)$/, '');
    if (label === '检测' && plain === label) return null;
    for (const [id, labels] of Object.entries(presets)) {
      if (labels.includes(label)) return { type: 'preset', id };
    }

    // Do not join separated numbers, e.g. "1 0°".
    if (/\d\s+\d/.test(plain)) return null;
    const s = plain.replace(/\s+/g, '').replace(/−/g, '-')
      .replace(/[零一二两三四五六七八九十百]+(?:点[零一二三四五六七八九]+)?/g, chineseNumber)
      .replace(/负(?=\d)/g, '-').replace(/正(?=\d)/g, '+');
    let m = whole(s.replace(/再(?=(?:旋转|转动|转)[+-]?\d)/, ''), '(?:' + joints + ')(?:的?角度)?(旋转到|转动到|转到|转至|调整到|调整至|调到|调至|设为|设置为|设置到|到|=|to|旋转|转动|转|增加|减少|加|减|rotateby|by|[+-])([+-]?' + decimal + ')' + angle);
    if (m) {
      const [, a, b, verb, amount] = m;
      const relative = /^(?:旋转|转动|转|增加|减少|加|减|rotateby|by|[+-])$/.test(verb);
      if (relative && /^(?:增加|减少|加|减|[+-])$/.test(verb) && /^[+-]/.test(amount)) return null;
      const value = Number(amount) * (/^(?:减少|减|-)$/.test(verb) ? -1 : 1);
      return { type: 'joint', index: Number(a || b) - 1, relative, value: value * deg };
    }
    // A complete six-axis pose, with one explicit angular unit for the vector.
    const triple = '([+-]?' + decimal + '),([+-]?' + decimal + '),([+-]?' + decimal + ')';
    m = whole(s, '(?:关节角度?|六轴姿态|6轴姿态|joints)(?:设为|设置为|=|:|to)?' + triple + ',' + triple + angle);
    if (m) return { type: 'joints', values: m.slice(1).map(n => Number(n) * deg) };

    if (whole(s, gap + '(?:全部|完全)?(?:打开|张开|全开|松开|open)|(?:打开|张开|松开|open)' + gap)) return { type: 'grip', value: .1 };
    if (whole(s, gap + '(?:全部|完全)?(?:闭合|合拢|关闭|全闭|夹紧|close)|(?:闭合|合拢|关闭|夹紧|close)' + gap)) return { type: 'grip', value: 0 };
    m = whole(s, gap + '(?:的)?(?:开度|开口)?(再张开|再打开|再开|再闭合|再合拢|再关|增加|减少|加|减|[+-]|张开到?|打开到?|开到|闭合到|合到|调整到|调到|设为|设置为|设置到|到|=|to|openby|closeby|open(?:to)?)?(' + decimal + ')' + length);
    if (m) {
      const relative = /^(?:再.+|增加|减少|加|减|[+-]|openby|closeby)$/.test(m[1]);
      const sign = /^(?:再闭合|再合拢|再关|减少|减|-|closeby)$/.test(m[1]) ? -1 : 1;
      return { type: 'grip', relative, value: sign * mm(m[2], m[3]) / 1000 };
    }

    const tcp = s.replace(/,?(?:保持(?:当前|原有)?(?:姿态|朝向)(?:不变)?|姿态不变|朝向不变)$/, '');
    const prefix = '(?:移动|move)?' + end;
    m = whole(s, prefix + '(?:沿|绕)?([xyz])(?:轴)?(?:旋转|转动|转|rotate)([+-]?' + decimal + ')' + angle)
      || whole(s, prefix + 'rotate([xyz])(?:by)?([+-]?' + decimal + ')' + angle);
    if (m) return { type: 'turn', axis: 'xyz'.indexOf(m[1]), value: Number(m[2]) * deg };
    m = whole(tcp, prefix + '(?:沿)?([xyz])(?:轴)?(?:移动|平移|move|by)?([+-]?' + decimal + ')' + length);
    if (m) return { type: 'shift', axis: 'xyz'.indexOf(m[1]), value: mm(m[2], m[3]) / 1000 };
    m = whole(tcp, '(?:' + prefix + '(?:移动|平移|move)?(?:往|向|朝)?|往|向|朝)(上|下|左|右|前|后|抬高|抬起|提升|升高|降低|下降|下移|forward|back|left|right|up|down)(?:移动|平移|移|挪|抬|by)?(' + decimal + ')' + length);
    if (m) {
      const dir = m[1].replace(/^(抬高|抬起|提升|升高)$/, '上').replace(/^(降低|下降|下移)$/, '下');
      const [axis, sign] = positions[dir];
      return { type: 'shift', axis, value: sign * mm(m[2], m[3]) / 1000 };
    }
    m = whole(tcp, prefix + '(?:移动到|移到|到|moveto|to)(?:xyz[:=]?)?' + triple + length +
      '(?:,?rpy[:=]?' + triple + angle + ')?');
    if (m && (tcp === s || !m[5])) return { type: 'tcp', xyz: m.slice(1, 4).map(n => mm(n, m[4]) / 1000),
      rpy: m[5] == null ? null : m.slice(5).map(n => Number(n) * deg) };
    const coord = '=?([+-]?' + decimal + ')' + length;
    m = whole(tcp, prefix + '(?:移动到|移到|到|moveto|to)x' + coord + ',?y' + coord + ',?z' + coord);
    if (m) return { type: 'tcp', xyz: [1, 3, 5].map(i => mm(m[i], m[i + 1]) / 1000), rpy: null };
    return null;
  }

  // Spoken forms have to pass two independent checks. Qwen can identify
  // the family of a single request but never supplies numbers, axes, signs,
  // units or tools. The original instruction still has to match in full.
  function spokenCommand(text) {
    if (text.length > 120) return null;
    const spoken = text.normalize('NFKC').trim().replace(/[。.!]+$/, '')
      .replace(/^(?:请你|麻烦你|我想让|我需要|给我|帮忙)/, '')
      .replace(/(?:慢慢地?|轻轻地?|平稳地?|缓慢地?)/, '')
      .replace(/(?:一下|吧|一下吧)$/, '')
      .replace(/朝着|往着/, '向').replace(/([前后左右上下])(?:边|方)(?!工作)/, '$1')
      .replace(/挪动|挪一下|挪个/, '移动').replace(/调成|改成|设置成/, '设为')
      .replace(/多转动|多转|多旋转/, '增加').replace(/换到|切到|摆到/, '切换到');
    const command = read(spoken);
    return ['joint', 'grip', 'shift', 'turn', 'preset'].includes(command?.type) ? command : null;
  }

  async function interpret(text, signal) {
    const command = spokenCommand(text);
    if (!command || signal.aborted) return null;
    try {
      const response = await fetch('/api/llm/hardware-intent', {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ text }), signal
      });
      if (!response.ok || signal.aborted) return null;
      const result = await response.json();
      return !signal.aborted && result.ok === true && result.category === command.type ? command : null;
    } catch { return null; }
  }

  window.ReBotArmCommands = { read, spokenCommand, interpret, presets };
})();

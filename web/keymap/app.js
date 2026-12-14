/* 知言 keymap config — Web Serial CDC */

const DEFAULT = {
  voice: { modifiers: 0x90, keycode: 0x00 }, // RCtrl|RGui
  yes: { modifiers: 0x00, keycode: 0x28 },   // Enter
  no: { modifiers: 0x00, keycode: 0x2a },    // Backspace
};

const CODE_TO_HID = {
  KeyA: 0x04, KeyB: 0x05, KeyC: 0x06, KeyD: 0x07, KeyE: 0x08, KeyF: 0x09,
  KeyG: 0x0a, KeyH: 0x0b, KeyI: 0x0c, KeyJ: 0x0d, KeyK: 0x0e, KeyL: 0x0f,
  KeyM: 0x10, KeyN: 0x11, KeyO: 0x12, KeyP: 0x13, KeyQ: 0x14, KeyR: 0x15,
  KeyS: 0x16, KeyT: 0x17, KeyU: 0x18, KeyV: 0x19, KeyW: 0x1a, KeyX: 0x1b,
  KeyY: 0x1c, KeyZ: 0x1d,
  Digit1: 0x1e, Digit2: 0x1f, Digit3: 0x20, Digit4: 0x21, Digit5: 0x22,
  Digit6: 0x23, Digit7: 0x24, Digit8: 0x25, Digit9: 0x26, Digit0: 0x27,
  Enter: 0x28, Escape: 0x29, Backspace: 0x2a, Tab: 0x2b, Space: 0x2c,
  Minus: 0x2d, Equal: 0x2e, BracketLeft: 0x2f, BracketRight: 0x30,
  Backslash: 0x31, Semicolon: 0x33, Quote: 0x34, Backquote: 0x35,
  Comma: 0x36, Period: 0x37, Slash: 0x38, CapsLock: 0x39,
  F1: 0x3a, F2: 0x3b, F3: 0x3c, F4: 0x3d, F5: 0x3e, F6: 0x3f,
  F7: 0x40, F8: 0x41, F9: 0x42, F10: 0x43, F11: 0x44, F12: 0x45,
  PrintScreen: 0x46, ScrollLock: 0x47, Pause: 0x48, Insert: 0x49,
  Home: 0x4a, PageUp: 0x4b, Delete: 0x4c, End: 0x4d, PageDown: 0x4e,
  ArrowRight: 0x4f, ArrowLeft: 0x50, ArrowDown: 0x51, ArrowUp: 0x52,
};

const IS_MAC = /Mac|iPhone|iPad/i.test(navigator.platform || navigator.userAgent || "");

/** HID modifier bits — labels follow host OS. */
const MOD_GROUPS = IS_MAC
  ? [
      {
        label: "⌘",
        bits: [
          { bit: 0x08, label: "左 ⌘" },
          { bit: 0x80, label: "右 ⌘" },
        ],
      },
      {
        label: "⌥",
        bits: [
          { bit: 0x04, label: "左 ⌥" },
          { bit: 0x40, label: "右 ⌥" },
        ],
      },
      {
        label: "Shift",
        bits: [
          { bit: 0x02, label: "左 Shift" },
          { bit: 0x20, label: "右 Shift" },
        ],
      },
      {
        label: "Ctrl",
        bits: [
          { bit: 0x01, label: "左 Ctrl" },
          { bit: 0x10, label: "右 Ctrl" },
        ],
      },
    ]
  : [
      {
        label: "Win",
        bits: [
          { bit: 0x08, label: "左 Win" },
          { bit: 0x80, label: "右 Win" },
        ],
      },
      {
        label: "Alt",
        bits: [
          { bit: 0x04, label: "左 Alt" },
          { bit: 0x40, label: "右 Alt" },
        ],
      },
      {
        label: "Shift",
        bits: [
          { bit: 0x02, label: "左 Shift" },
          { bit: 0x20, label: "右 Shift" },
        ],
      },
      {
        label: "Ctrl",
        bits: [
          { bit: 0x01, label: "左 Ctrl" },
          { bit: 0x10, label: "右 Ctrl" },
        ],
      },
    ];

const MOD_NAMES = MOD_GROUPS.flatMap((g) => g.bits.map((b) => [b.bit, b.label]));

const HID_NAMES = Object.fromEntries(
  Object.entries(CODE_TO_HID).map(([k, v]) => [v, k.replace(/^Key|^Digit/, "")])
);
HID_NAMES[0x28] = "Enter";
HID_NAMES[0x2a] = "Backspace";
HID_NAMES[0x2c] = "Space";
HID_NAMES[0x29] = "Esc";

const PRESETS = [
  {
    label: IS_MAC ? "右Ctrl+右⌥" : "右Ctrl+右Alt",
    slot: "voice",
    binding: { modifiers: 0x50, keycode: 0x00 }, // RCtrl|RAlt
  },
  {
    label: IS_MAC ? "豆包（右Ctrl+右⌘）" : "豆包（右Ctrl+右Win）",
    slot: "voice",
    binding: { ...DEFAULT.voice },
  },
  { label: "Enter", slot: "yes", binding: { ...DEFAULT.yes } },
  { label: "Backspace", slot: "no", binding: { ...DEFAULT.no } },
  { label: "Space", slot: "yes", binding: { modifiers: 0, keycode: 0x2c } },
  { label: "Esc", slot: "no", binding: { modifiers: 0, keycode: 0x29 } },
];

const SLOT_TITLE = { voice: "Voice", yes: "Yes", no: "No" };

let port = null;

/* ============================================================================
   数据调试：状态容器（必须定义在 setConnected 之前）
   ============================================================================
   为什么放这么靠前: setConnected() 在脚本初始化早期就会被调用一次，它要刷新
   调试页的统计。如果 dbg/dbgEl 定义在文件末尾，那一时刻它们还在 TDZ 里，
   一访问就抛 "Cannot access before initialization"。实测踩过这个坑。

   不缓存 DOM 引用: 同上，早期查询时相关元素可能还没被前面的代码碰到；
   每次实时 getElementById 最稳，渲染本来就 100 ms 一次，开销可忽略。
   */
const dbgEl = (id) => document.getElementById(id);

const dbg = {
  entries: [],      /* {ts, kind, body, hex} */
  paused: false,
  rendered: 0,      /* 已渲染条数（增量追加用） */
  bytes: 0,
  lines: 0,
  frames: 0,
  badFrames: 0,
  dirty: false,
  MAX: 3000,        /* 上限：再多会把浏览器拖卡，调试也不需要那么久的历史 */
};
let reader = null;
let writer = null;
let readBuf = "";
let map = structuredClone(DEFAULT);
let focusSlot = "voice";
let recording = null; // slot name
let peakMods = 0;
let modsDown = new Set();
/** Mirrors map[focusSlot].modifiers for chip UI + optional keyboard capture. */
let stickyMods = 0;
/** PWM duty 0–255 — last value we intend / show in the UI. */
let blDuty = 64;
/** True while pointer is down on the slider — never fight the thumb. */
let blDragging = false;
let blTimer = null;
let blSending = false;
/** Latest duty requested while a send is in flight. */
let blPending = null;
/** Physical handheld key state from CDC `key N down|up`. */
const hwDown = { voice: false, yes: false, no: false };
/** Pointer press on the on-page mock. */
const uiDown = { voice: false, yes: false, no: false };
const KEY_ID_TO_SLOT = ["voice", "yes", "no"];
let cdcDrainTimer = null;

/* —— 160×80 handheld LCD preview (mirrors firmware vk_ui) —— */
const LCD = {
  W: 160,
  H: 80,
  BG: "#0b0c10",
  TIME: "#dcbc8c",
  MUTED: "#6e7480",
  DIM: "#30343e",
  FRAME: "#a0a8b4",
  SAGE: "#60c484",
  CLAY: "#dc6058",
  WARM: "#ecb048",
  TALK: "#e89878",
  YES: "#6ec88c",
  NO: "#e8786c",
  SEG_OFF: "#1c2028",
};
const DIGIT_3X5 = [
  [0x7, 0x5, 0x5, 0x5, 0x7],
  [0x2, 0x6, 0x2, 0x2, 0x7],
  [0x7, 0x1, 0x7, 0x4, 0x7],
  [0x7, 0x1, 0x7, 0x1, 0x7],
  [0x5, 0x5, 0x7, 0x1, 0x1],
  [0x7, 0x4, 0x7, 0x1, 0x7],
  [0x7, 0x4, 0x7, 0x5, 0x7],
  [0x7, 0x1, 0x1, 0x1, 0x1],
  [0x7, 0x5, 0x7, 0x5, 0x7],
  [0x7, 0x5, 0x7, 0x1, 0x7],
];
/* 5×7 column-major bit0=top for a–z / space (subset used for flash text) */
const FONT5X7 = {
  " ": [0, 0, 0, 0, 0],
  a: [0x20, 0x54, 0x54, 0x54, 0x78],
  e: [0x38, 0x54, 0x54, 0x54, 0x18],
  i: [0x00, 0x44, 0x7d, 0x40, 0x00],
  k: [0x7f, 0x10, 0x28, 0x44, 0x00],
  l: [0x00, 0x41, 0x7f, 0x40, 0x00],
  n: [0x7c, 0x08, 0x04, 0x04, 0x78],
  o: [0x38, 0x44, 0x44, 0x44, 0x38],
  p: [0x7c, 0x14, 0x14, 0x14, 0x08],
  r: [0x7c, 0x08, 0x04, 0x04, 0x08],
  s: [0x48, 0x54, 0x54, 0x54, 0x20],
  t: [0x04, 0x3f, 0x44, 0x40, 0x20],
  w: [0x3c, 0x40, 0x30, 0x40, 0x3c],
  y: [0x0c, 0x50, 0x50, 0x50, 0x3c],
  "%": [0x23, 0x13, 0x08, 0x64, 0x62],
  "0": [0x3e, 0x51, 0x49, 0x45, 0x3e],
  "1": [0x00, 0x42, 0x7f, 0x40, 0x00],
  "2": [0x42, 0x61, 0x51, 0x49, 0x46],
  "3": [0x21, 0x41, 0x45, 0x4b, 0x31],
  "4": [0x18, 0x14, 0x12, 0x7f, 0x10],
  "5": [0x27, 0x45, 0x45, 0x45, 0x39],
  "6": [0x3c, 0x4a, 0x49, 0x49, 0x30],
  "7": [0x01, 0x71, 0x09, 0x05, 0x03],
  "8": [0x36, 0x49, 0x49, 0x49, 0x36],
  "9": [0x06, 0x49, 0x49, 0x29, 0x1e],
};

let lcdMode = "idle"; /* idle | talk | yes | no | pair | away */
let lcdLinked = false;
let lcdBatPct = 87;
let lcdFlashTimer = null;
let lcdClockTimer = null;
let statusTimer = null;
let lcdUnix = 0; /* last status/sync unix from device; 0 = no wall clock yet */
let lcdUnixAt = 0; /* Date.now() when lcdUnix was captured */
const waitPupImg = new Image();
waitPupImg.src = "wait.png";
waitPupImg.onload = () => {
  if (typeof paintLcd === "function") paintLcd();
};

function lcdCtx() {
  const c = $("lcdCanvas");
  return c ? c.getContext("2d") : null;
}

function lcdFill(ctx, color) {
  ctx.fillStyle = color;
  ctx.fillRect(0, 0, LCD.W, LCD.H);
}

function lcdRect(ctx, x, y, w, h, color) {
  ctx.fillStyle = color;
  ctx.fillRect(x, y, w, h);
}

function lcdBlock(ctx, x, y, cell, color) {
  const s = Math.max(1, cell - 1);
  lcdRect(ctx, x, y, s, s, color);
}

function lcdDigit(ctx, x, y, digit, cell, color) {
  const rows = DIGIT_3X5[digit];
  if (!rows) return;
  for (let row = 0; row < 5; row++) {
    for (let col = 0; col < 3; col++) {
      if (rows[row] & (1 << (2 - col))) {
        lcdBlock(ctx, x + col * cell, y + row * cell, cell, color);
      }
    }
  }
}

function lcdColon(ctx, x, y, cell, color) {
  const s = Math.max(2, cell - 1);
  lcdRect(ctx, x, y + cell, s, s, color);
  lcdRect(ctx, x, y + cell * 3, s, s, color);
}

function lcdClock(ctx, hour, minute, valid) {
  const cell = 6;
  const gw = 3 * cell;
  const gap = 4;
  const colonW = cell;
  const total = gw * 4 + colonW + gap * 4;
  let x = Math.floor((LCD.W - total) / 2);
  const y = 26;
  const c = valid ? LCD.TIME : LCD.MUTED;
  if (!valid) {
    for (let i = 0; i < 4; i++) {
      let gx = x + i * (gw + gap);
      if (i >= 2) gx += colonW + gap;
      lcdRect(ctx, gx + cell / 2, y + 2 * cell, gw - cell, cell - 1, c);
    }
    lcdColon(ctx, x + 2 * (gw + gap), y, cell, LCD.DIM);
    return;
  }
  lcdDigit(ctx, x, y, Math.floor(hour / 10), cell, c);
  x += gw + gap;
  lcdDigit(ctx, x, y, hour % 10, cell, c);
  x += gw + gap;
  lcdColon(ctx, x, y, cell, LCD.WARM);
  x += colonW + gap;
  lcdDigit(ctx, x, y, Math.floor(minute / 10), cell, c);
  x += gw + gap;
  lcdDigit(ctx, x, y, minute % 10, cell, c);
}

function lcdGlyph(ctx, x, y, ch, scale, color) {
  const g = FONT5X7[ch] || FONT5X7[" "];
  for (let col = 0; col < 5; col++) {
    for (let row = 0; row < 7; row++) {
      if (g[col] & (1 << row)) {
        lcdRect(ctx, x + col * scale, y + row * scale, scale, scale, color);
      }
    }
  }
}

function lcdText(ctx, x, y, text, scale, gap, color) {
  let cx = x;
  for (const ch of text) {
    lcdGlyph(ctx, cx, y, ch, scale, color);
    cx += 5 * scale + gap;
  }
}

function lcdTextCentered(ctx, y, text, scale, gap, color) {
  const n = text.length;
  const w = n * (5 * scale) + (n - 1) * gap;
  lcdText(ctx, Math.floor((LCD.W - w) / 2), y, text, scale, gap, color);
}

function lcdPip(ctx, linked, pairing) {
  const x = 8;
  const y = 6;
  const fill = pairing ? LCD.WARM : linked ? LCD.SAGE : LCD.DIM;
  lcdRect(ctx, x + 1, y, 3, 5, fill);
  lcdRect(ctx, x, y + 1, 5, 3, fill);
  if (!linked && !pairing) {
    lcdRect(ctx, x + 1, y + 1, 3, 3, LCD.BG);
    lcdRect(ctx, x + 2, y + 2, 1, 1, LCD.MUTED);
  }
}

function lcdBattery(ctx, pct) {
  pct = Math.max(0, Math.min(100, pct | 0));
  const label = `${pct}%`;
  /* 5px glyph + 1px gap → width ≈ n*6 - 1 */
  const tw = label.length * 6 - 1;
  const iconX = 128;
  const iconY = 4;
  const iconW = 26;
  const iconH = 12;
  lcdText(ctx, iconX - tw - 3, 6, label, 1, 1, LCD.FRAME);

  lcdRect(ctx, iconX, iconY, iconW, 1, LCD.FRAME);
  lcdRect(ctx, iconX, iconY + iconH - 1, iconW, 1, LCD.FRAME);
  lcdRect(ctx, iconX, iconY, 1, iconH, LCD.FRAME);
  lcdRect(ctx, iconX + iconW - 1, iconY, 1, iconH, LCD.FRAME);
  lcdRect(ctx, iconX + iconW, iconY + 3, 3, iconH - 6, LCD.FRAME);

  let segs = 0;
  if (pct >= 75) segs = 4;
  else if (pct >= 50) segs = 3;
  else if (pct >= 25) segs = 2;
  else if (pct > 0) segs = 1;
  const fillc = pct < 20 ? LCD.CLAY : pct < 50 ? LCD.WARM : LCD.SAGE;
  for (let i = 0; i < 4; i++) {
    const sx = iconX + 3 + i * 5;
    lcdRect(ctx, sx, iconY + 3, 4, iconH - 6, i < segs ? fillc : LCD.SEG_OFF);
  }
}

function lcdStatusBar(ctx, linked, pairing) {
  const c = pairing ? LCD.WARM : linked ? LCD.SAGE : LCD.DIM;
  lcdRect(ctx, 20, 74, 120, 2, c);
}

function lcdNowHM() {
  if (lcdUnix > 1000000000) {
    const unix = lcdUnix + Math.floor((Date.now() - lcdUnixAt) / 1000);
    /* Device reports UTC epoch; display UTC+8 like firmware default. */
    const local = new Date((unix + 8 * 3600) * 1000);
    return {
      hour: local.getUTCHours(),
      minute: local.getUTCMinutes(),
      valid: true,
    };
  }
  return { hour: 0, minute: 0, valid: false };
}

function lcdWaitPup(ctx) {
  if (waitPupImg.complete && waitPupImg.naturalWidth > 0) {
    ctx.drawImage(waitPupImg, 0, 0, LCD.W, LCD.H);
    return;
  }
  lcdTextCentered(ctx, 34, "wait", 2, 2, LCD.MUTED);
}

function paintLcd() {
  const ctx = lcdCtx();
  if (!ctx) return;
  const pairing = lcdMode === "pair";
  const { hour, minute, valid } = lcdNowHM();
  /* Wait-pup only when there is no wall clock yet. */
  const showWait = (lcdMode === "idle" || lcdMode === "away") && !valid;
  if (showWait) {
    lcdWaitPup(ctx);
    return;
  }

  lcdFill(ctx, LCD.BG);
  lcdPip(ctx, lcdLinked, pairing);
  lcdBattery(ctx, lcdBatPct);
  lcdStatusBar(ctx, lcdLinked, pairing);

  switch (lcdMode) {
    case "pair":
      lcdTextCentered(ctx, 32, "pair", 3, 3, LCD.WARM);
      break;
    case "talk":
      lcdTextCentered(ctx, 30, "talk", 3, 3, LCD.TALK);
      lcdRect(ctx, 48, 60, 64, 3, LCD.DIM);
      lcdRect(ctx, 48, 60, 40, 3, LCD.TALK);
      break;
    case "yes":
      lcdTextCentered(ctx, 30, "yes", 3, 4, LCD.YES);
      break;
    case "no":
      lcdTextCentered(ctx, 30, "no", 3, 4, LCD.NO);
      break;
    case "away":
      lcdClock(ctx, hour, minute, valid);
      lcdTextCentered(ctx, 64, "away", 1, 1, LCD.MUTED);
      break;
    default:
      lcdClock(ctx, hour, minute, valid);
      break;
  }
}

function setLcdMode(mode, flashMs) {
  lcdMode = mode;
  paintLcd();
  if (lcdFlashTimer) {
    clearTimeout(lcdFlashTimer);
    lcdFlashTimer = null;
  }
  if (flashMs) {
    lcdFlashTimer = setTimeout(() => {
      lcdFlashTimer = null;
      lcdMode = "idle";
      paintLcd();
    }, flashMs);
  }
}

function renderBl({ forceSlider = false } = {}) {
  const pct = dutyToPercent(blDuty);
  const range = $("blRange");
  const label = $("blValue");
  /* While dragging, the browser owns the thumb — rewriting value causes jump-back. */
  if (range && (forceSlider || (!blDragging && document.activeElement !== range))) {
    range.value = String(pct);
  }
  if (label) label.textContent = `${pct}%`;
  const screen = $("deviceScreen");
  if (screen) screen.style.setProperty("--bl", String(Math.max(0, Math.min(1, blDuty / 255))));
}

function parseWireBl(line) {
  const m = String(line).trim().match(/^B\s*=\s*(\d+)/i);
  if (m) return Math.max(0, Math.min(255, Number(m[1])));
  const m2 = String(line).trim().match(/\bB\s+(\d+)\b/i);
  if (m2) return Math.max(0, Math.min(255, Number(m2[1])));
  return null;
}

const NAME_TO_HID = {
  ...Object.fromEntries(
    Object.entries(CODE_TO_HID).flatMap(([code, hid]) => {
      const short = code.replace(/^Key|^Digit/, "").toLowerCase();
      return [[short, hid], [code.toLowerCase(), hid]];
    })
  ),
  enter: 0x28, return: 0x28, esc: 0x29, escape: 0x29,
  backspace: 0x2a, bksp: 0x2a, delete: 0x4c, tab: 0x2b, space: 0x2c, " ": 0x2c,
};

const $ = (id) => document.getElementById(id);
const log = (msg) => { $("log").textContent = msg; };

function eventMods(e) {
  let m = 0;
  if (e.ctrlKey) m |= e.location === 2 ? 0x10 : 0x01;
  if (e.shiftKey) m |= e.location === 2 ? 0x20 : 0x02;
  if (e.altKey) m |= e.location === 2 ? 0x40 : 0x04;
  if (e.metaKey) m |= e.location === 2 ? 0x80 : 0x08;
  /* Prefer explicit code for left/right when available */
  if (e.code === "ControlLeft") m = (m & ~0x11) | 0x01;
  if (e.code === "ControlRight") m = (m & ~0x11) | 0x10;
  if (e.code === "ShiftLeft") m = (m & ~0x22) | 0x02;
  if (e.code === "ShiftRight") m = (m & ~0x22) | 0x20;
  if (e.code === "AltLeft") m = (m & ~0x44) | 0x04;
  if (e.code === "AltRight") m = (m & ~0x44) | 0x40;
  if (e.code === "MetaLeft") m = (m & ~0x88) | 0x08;
  if (e.code === "MetaRight") m = (m & ~0x88) | 0x80;
  return m;
}

function isModifierCode(code) {
  return /^(Control|Shift|Alt|Meta)(Left|Right)$/.test(code);
}

function formatBinding(b) {
  if (!b || (b.modifiers === 0 && b.keycode === 0)) return "（空）";
  const parts = [];
  for (const [bit, name] of MOD_NAMES) {
    if (b.modifiers & bit) parts.push(name);
  }
  if (b.keycode) {
    parts.push(HID_NAMES[b.keycode] || `0x${b.keycode.toString(16)}`);
  }
  return parts.join(" + ");
}

function bindingToWire(b) {
  return `${b.modifiers.toString(16).padStart(2, "0")}:${b.keycode.toString(16).padStart(2, "0")}`.toUpperCase();
}

function parseWireMap(line) {
  /* K=90:00,00:28,00:2A */
  const m = line.match(/K[= ]?\s*([0-9A-Fa-f]{2}):([0-9A-Fa-f]{2}),([0-9A-Fa-f]{2}):([0-9A-Fa-f]{2}),([0-9A-Fa-f]{2}):([0-9A-Fa-f]{2})/);
  if (!m) return null;
  return {
    voice: { modifiers: parseInt(m[1], 16), keycode: parseInt(m[2], 16) },
    yes: { modifiers: parseInt(m[3], 16), keycode: parseInt(m[4], 16) },
    no: { modifiers: parseInt(m[5], 16), keycode: parseInt(m[6], 16) },
  };
}

function dutyToPercent(duty) {
  return Math.round((Number(duty) / 255) * 100);
}

function percentToDuty(pct) {
  const p = Math.max(0, Math.min(100, Number(pct) || 0));
  return Math.round((p / 100) * 255);
}

function render() {
  for (const slot of ["voice", "yes", "no"]) {
    $(`label-${slot}`).textContent = formatBinding(map[slot]);
    const card = document.querySelector(`.keycard[data-slot="${slot}"]`);
    card.classList.toggle("focus", focusSlot === slot);
    const recBtn = card.querySelector("[data-rec]");
    recBtn.classList.toggle("recording", recording === slot);
    recBtn.textContent = recording === slot ? "录制中…" : "键盘录制";
  }
  const nameEl = $("focusName");
  if (nameEl) nameEl.textContent = SLOT_TITLE[focusSlot] || focusSlot;
  stickyMods = map[focusSlot]?.modifiers || 0;
  document.querySelectorAll("#modChips [data-mod]").forEach((btn) => {
    const bit = Number(btn.dataset.mod);
    btn.classList.toggle("on", (stickyMods & bit) !== 0);
  });
  syncKeyCaps();
  renderBl();
}

function selectSlot(slot) {
  focusSlot = slot;
  stickyMods = map[slot]?.modifiers || 0;
  if (recording && recording !== slot) stopRecord();
  render();
}

function toggleModBit(bit) {
  const prev = map[focusSlot] || { modifiers: 0, keycode: 0 };
  const nextMods = prev.modifiers ^ bit;
  map[focusSlot] = { modifiers: nextMods, keycode: prev.keycode };
  stickyMods = nextMods;
  render();
  log(`${SLOT_TITLE[focusSlot]} → ${formatBinding(map[focusSlot])} · 记得「保存到设备」`);
}

function clearModsKeepKey() {
  const prev = map[focusSlot] || { modifiers: 0, keycode: 0 };
  map[focusSlot] = { modifiers: 0, keycode: prev.keycode };
  stickyMods = 0;
  render();
  log(`${SLOT_TITLE[focusSlot]} → ${formatBinding(map[focusSlot])}`);
}

function clearKeyKeepMods() {
  const prev = map[focusSlot] || { modifiers: 0, keycode: 0 };
  map[focusSlot] = { modifiers: prev.modifiers, keycode: 0 };
  stickyMods = prev.modifiers;
  render();
  log(`${SLOT_TITLE[focusSlot]} → ${formatBinding(map[focusSlot])}`);
}

function syncKeyCaps() {
  document.querySelectorAll(".vk-key[data-slot]").forEach((cap) => {
    const slot = cap.dataset.slot;
    cap.classList.toggle("focus", focusSlot === slot);
    cap.classList.toggle("pressed", !!(hwDown[slot] || uiDown[slot]));
  });
}

function applyHwKey(id, down) {
  const slot = KEY_ID_TO_SLOT[id];
  if (!slot) return;
  const was = hwDown[slot];
  hwDown[slot] = down;
  if (down && !was) {
    if (slot === "voice") setLcdMode("talk");
    else if (slot === "yes") setLcdMode("yes");
    else if (slot === "no") setLcdMode("no");
  } else if (!down && was) {
    if (slot === "voice" && lcdMode === "talk" && !uiDown.voice) setLcdMode("idle");
    else if (slot === "yes" && lcdMode === "yes" && !uiDown.yes) setLcdMode("idle");
    else if (slot === "no" && lcdMode === "no" && !uiDown.no) setLcdMode("idle");
  }
  syncKeyCaps();
}

/** Handle async CDC lines; returns true if consumed (not a command reply). */
function handleCdcLine(line) {
  const m = String(line).trim().match(/^key\s+(\d+)\s+(down|up)\b/i);
  if (!m) return false;
  applyHwKey(Number(m[1]), m[2].toLowerCase() === "down");
  return true;
}

function drainCdc() {
  if (!readBuf) return;
  if (!readBuf.includes("\n") && !readBuf.includes("\r")) return;
  const lines = readBuf.split(/\r?\n/);
  readBuf = lines.pop() || "";
  for (const line of lines) handleCdcLine(line);
}

function clearCdcForCmd() {
  drainCdc();
  readBuf = "";
}

function stopCdcDrain() {
  if (cdcDrainTimer) {
    clearInterval(cdcDrainTimer);
    cdcDrainTimer = null;
  }
}

function startCdcDrain() {
  stopCdcDrain();
  cdcDrainTimer = setInterval(drainCdc, 40);
}

/** Only a normal key — modifiers come from chips. */
function parseKeyOnly(text) {
  const raw = text.trim().toLowerCase();
  if (!raw) return null;
  if (NAME_TO_HID[raw] != null) return NAME_TO_HID[raw];
  if (raw.length === 1 && NAME_TO_HID[raw] != null) return NAME_TO_HID[raw];
  return null;
}

function applyStickyWithKey() {
  const keycode = parseKeyOnly($("keyInput").value);
  if (keycode == null) {
    log("普通键无法识别：填 V、Enter、Space 等（修饰键请点上面的按钮）");
    return;
  }
  const binding = { modifiers: map[focusSlot]?.modifiers || 0, keycode };
  map[focusSlot] = binding;
  stickyMods = binding.modifiers;
  render();
  log(`${SLOT_TITLE[focusSlot]} → ${formatBinding(binding)} · 记得「保存到设备」`);
}

function setConnected(on) {
  /* 调试页的统计要跟着连接状态走: 未连接时显示"未连接"而不是残留旧数字。
     dbgUpdateStat 定义在文件末尾, 函数声明会提升, 这里可以直接调。 */
  if (typeof dbgUpdateStat === "function") dbgUpdateStat();
  $("status").textContent = on ? "已连接" : "未连接";
  $("status").classList.toggle("on", on);
  $("status").classList.toggle("off", !on);
  const btnIn = $("btnConnect");
  const btnOut = $("btnDisconnect");
  if (btnIn) {
    btnIn.hidden = !!on;
    btnIn.disabled = false;
  }
  if (btnOut) {
    btnOut.hidden = !on;
  }
  $("btnPickPort").hidden = !!on;
  $("btnLoad").disabled = !on;
  $("btnSave").disabled = !on;
  $("btnReset").disabled = !on;
  $("blRange").disabled = !on;
  const idleEl = $("idleBlank");
  if (idleEl) idleEl.disabled = !on;
  const ecoEl = $("ecoRadio");
  if (ecoEl) ecoEl.disabled = !on;
  syncEcoIdleUi();
  if (!on) {
    lcdLinked = false;
    if (!lcdFlashTimer) lcdMode = "idle";
    paintLcd();
  }
  /* OTA 区块的可用性完全跟着连接状态走，统一在这里刷，避免两处规则打架 */
  otaSyncButtons();
}

/** Eco forces idle blank on device — lock the checkbox while eco is on. */
function syncEcoIdleUi() {
  const idleEl = $("idleBlank");
  const ecoEl = $("ecoRadio");
  if (!idleEl || !ecoEl) return;
  if (ecoEl.checked && writer) {
    idleEl.checked = true;
    idleEl.disabled = true;
  } else if (writer) {
    idleEl.disabled = false;
  }
}

/** After serial picker closes, focus would stick on Connect→Disconnect — move it away. */
function focusAfterConnect() {
  const dangerous = [$("btnConnect"), $("btnDisconnect"), $("btnPickPort")];
  for (const el of dangerous) {
    if (el && document.activeElement === el) el.blur();
  }
  const voice = document.querySelector('.keycard[data-slot="voice"]');
  if (voice) {
    if (!voice.hasAttribute("tabindex")) voice.tabIndex = 0;
    try {
      voice.focus({ preventScroll: true });
    } catch (_) {
      voice.focus();
    }
  }
}

async function writeLine(s) {
  if (!writer) throw new Error("not connected");
  await writer.write(new TextEncoder().encode(s.endsWith("\n") ? s : s + "\n"));
}

async function readUntil(pred, ms = 2000) {
  const start = Date.now();
  while (Date.now() - start < ms) {
    const lines = readBuf.split(/\r?\n/);
    readBuf = lines.pop() || "";
    for (const line of lines) {
      if (handleCdcLine(line)) continue;
      if (pred(line)) return line;
    }
    await new Promise((r) => setTimeout(r, 40));
  }
  return null;
}

/* —— CDC 字节分流：文本行 / 二进制帧 ——
 * 为什么要逐字节过状态机：一次 read() 回来的数据可能把一帧切成两半，也可能把一行
 * 文本切成两半 —— 只有按字节喂，边界才不依赖 USB 的分包运气。
 * 为什么能这样分流：现有文本命令全是 ASCII（K/B/I/E/T/S/P…），字节值都 < 0x80，
 * 永远不会出现 0xA5；所以见到 0xA5 0x5A 就一定是 OTA 二进制帧头，
 * 其余字节原样流进 readBuf，文本解析路径（drainCdc / readUntil）一行都不用改。
 */
const OTA_MAGIC0 = 0xa5;
const OTA_MAGIC1 = 0x5a;
/** 接收方向载荷上限：目前只有 ACK(3) / STAT(9)。超限说明是垃圾或半帧，
 *  不能按它分配缓冲，直接丢掉等下一个帧头。 */
const OTA_RX_PAYLOAD_MAX = 256;

const cdcDec = new TextDecoder();
let cdcTextBytes = []; /* 已收下、还没转成文本的字节 */
let cdcState = "text"; /* text | magic | type | len-lo | len-hi | payload | crc-lo | crc-hi */
let cdcFrameType = 0;
let cdcFrameLen = 0;
/** type + len(2) + payload —— 正好是 crc16 的覆盖范围，收齐后一次性校验。 */
let cdcFrameBody = null;
let cdcFramePos = 0;
let cdcCrcLo = 0;

function cdcFlushText() {
  if (!cdcTextBytes.length) return;
  const bytes = Uint8Array.from(cdcTextBytes);
  /* stream:true：某个多字节 UTF-8 字符若被切在两段之间，TextDecoder 自己接上 */
  const txt = cdcDec.decode(bytes, { stream: true });
  readBuf += txt;
  cdcTextBytes = [];
  /* 旁路嗅探：只记录，不影响上面的解析。
     stream 模式下不完整的多字节字符会解出空串，那种情况没有可读内容，跳过。 */
  if (txt) dbgPush("text", txt, bytes);
}

/** 换连接时清干净：上一根线留下的半帧不能算进这一根。 */
function cdcResetSplit() {
  cdcTextBytes = [];
  cdcState = "text";
  cdcFrameType = 0;
  cdcFrameLen = 0;
  cdcFrameBody = null;
  cdcFramePos = 0;
  cdcCrcLo = 0;
  try { cdcDec.decode(); } catch (_) { /* 丢掉解码器里残留的半字符 */ }
}

function cdcFeed(bytes) {
  for (let i = 0; i < bytes.length; i++) {
    const b = bytes[i];
    switch (cdcState) {
      case "text":
        if (b === OTA_MAGIC0) {
          cdcFlushText();
          cdcState = "magic";
        } else {
          cdcTextBytes.push(b);
        }
        break;
      case "magic":
        if (b === OTA_MAGIC1) cdcState = "type";
        else if (b === OTA_MAGIC0) { /* 连着两个 0xA5：重新等 0x5A */ }
        else {
          /* 0xA5 只是个普通字节（理论上不会发生）：还回文本流，当前字节重来一次 */
          cdcTextBytes.push(OTA_MAGIC0);
          cdcState = "text";
          i--;
        }
        break;
      case "type":
        cdcFrameType = b;
        cdcState = "len-lo";
        break;
      case "len-lo":
        cdcFrameLen = b;
        cdcState = "len-hi";
        break;
      case "len-hi":
        cdcFrameLen |= b << 8;
        if (cdcFrameLen > OTA_RX_PAYLOAD_MAX) {
          ota.rxBadFrames++;
          dbgPush("error", `帧长 ${cdcFrameLen} 超过上限 ${OTA_RX_PAYLOAD_MAX}，丢弃并重新找帧头`);
          cdcState = "text";
          break;
        }
        cdcFrameBody = new Uint8Array(3 + cdcFrameLen);
        cdcFrameBody[0] = cdcFrameType;
        cdcFrameBody[1] = cdcFrameLen & 0xff;
        cdcFrameBody[2] = (cdcFrameLen >> 8) & 0xff;
        cdcFramePos = 0;
        cdcState = cdcFrameLen ? "payload" : "crc-lo";
        break;
      case "payload":
        cdcFrameBody[3 + cdcFramePos] = b;
        if (++cdcFramePos >= cdcFrameLen) cdcState = "crc-lo";
        break;
      case "crc-lo":
        cdcCrcLo = b;
        cdcState = "crc-hi";
        break;
      case "crc-hi": {
        const crc = (cdcCrcLo | (b << 8)) & 0xffff;
        const body = cdcFrameBody;
        cdcState = "text";
        cdcFrameBody = null;
        if (!body || crc16Of(body) !== crc) {
          /* 校验不过就当没收到：不猜、不半信半疑地喂给 OTA 状态机 */
          ota.rxBadFrames++;
          dbgPush("error",
            `CRC16 校验失败 type=0x${cdcFrameType.toString(16).padStart(2, "0")} ` +
            `len=${cdcFrameLen} 期望=0x${crc.toString(16)}`, body);
          break;
        }
        handleOtaFrame(cdcFrameType, body.subarray(3));
        /* 记一笔已通过的帧。hex 用 body（type+len2+payload），正好是 crc 覆盖范围 */
        dbgPush("frame",
          `type=0x${cdcFrameType.toString(16).padStart(2, "0")} ` +
          `len=${cdcFrameLen} crc=0x${crc.toString(16).padStart(4, "0")} OK`, body);
        break;
      }
      default:
        cdcState = "text";
        break;
    }
  }
  cdcFlushText();
}

async function pumpRead() {
  try {
    while (port && reader) {
      const { value, done } = await reader.read();
      if (done) break;
      if (value) cdcFeed(value);
    }
  } catch (_) {
    /* disconnected */
  }
}

function parseWireStatus(line) {
  /* S=1,87,01,1710000000 */
  const m = String(line).trim().match(/^S=(\d+)\s*,\s*(\d+)\s*,\s*([0-9A-Fa-f]+)\s*,\s*(\d+)/);
  if (!m) return null;
  return {
    linked: Number(m[1]) === 1,
    battery: Number(m[2]),
    flags: parseInt(m[3], 16),
    unix: Number(m[4]),
  };
}

async function syncTimeToDevice() {
  const unix = Math.floor(Date.now() / 1000);
  clearCdcForCmd();
  await writeLine(`T${unix}`);
  const line = await readUntil((l) => l.includes("time set") || l.startsWith("T=") || l.includes("T err"), 2000);
  if (!line || line.includes("err")) {
    log("授时失败");
    return false;
  }
  lcdUnix = unix;
  lcdUnixAt = Date.now();
  paintLcd();
  log(`已授时 ${new Date(unix * 1000).toLocaleString()}`);
  return true;
}

async function loadStatus() {
  if (!writer) return null;
  clearCdcForCmd();
  await writeLine("S?");
  const line = await readUntil((l) => /^S=/.test(l.trim()), 1500);
  const st = line && parseWireStatus(line);
  if (!st) return null;
  lcdLinked = st.linked;
  if (Number.isFinite(st.battery)) lcdBatPct = st.battery;
  if (st.unix > 1000000000) {
    lcdUnix = st.unix;
    lcdUnixAt = Date.now();
  }
  if (!lcdFlashTimer && (lcdMode === "idle" || lcdMode === "away")) {
    lcdMode = st.linked ? "idle" : "away";
  }
  paintLcd();
  return st;
}

function stopStatusPoll() {
  if (statusTimer) {
    clearInterval(statusTimer);
    statusTimer = null;
  }
  stopCdcDrain();
}

function startStatusPoll() {
  stopStatusPoll();
  startCdcDrain();
  statusTimer = setInterval(() => {
    loadStatus().catch(() => {});
  }, 1500);
}

async function loadBacklight() {
  if (blDragging || blTimer) return;
  clearCdcForCmd();
  await writeLine("B?");
  const line = await readUntil((l) => /^B[= ]/.test(l.trim()) || l.trim().startsWith("B="));
  const duty = line && parseWireBl(line);
  if (duty == null) {
    log("背光读取失败（可再拖一下滑条）");
    return;
  }
  if (blDragging || blTimer || blPending != null) return;
  blDuty = duty;
  renderBl({ forceSlider: true });
  log(`背光 ${dutyToPercent(blDuty)}%（PWM ${blDuty}）`);
}

function parseWireIdle(line) {
  const m = String(line).trim().match(/^I\s*=\s*(\d+)/i);
  if (!m) return null;
  return Number(m[1]) !== 0;
}

async function loadIdleBlank() {
  const el = $("idleBlank");
  if (!el || !writer) return;
  clearCdcForCmd();
  await writeLine("I?");
  const line = await readUntil((l) => /^I=/.test(l.trim()), 1500);
  const on = line && parseWireIdle(line);
  if (on == null) {
    log("闲置息屏读取失败");
    return;
  }
  el.checked = on;
  log(on ? "闲置息屏：开（约 20s）" : "闲置息屏：关");
}

async function sendIdleBlank(on) {
  if (!writer) return;
  clearCdcForCmd();
  await writeLine(on ? "I 1" : "I 0");
  const line = await readUntil(
    (l) => l.includes("I ok") || l.includes("I err") || /^I=/.test(l.trim()),
    1500
  );
  if (line && line.includes("err")) {
    log("闲置息屏设置失败");
    return;
  }
  const reported = line && parseWireIdle(line);
  const el = $("idleBlank");
  if (el && reported != null) el.checked = reported;
  const note = line && line.includes("no peer") ? "（手持未连接，已记在接收端）" : "";
  log(`闲置息屏：${(el && el.checked) || on ? "开" : "关"}${note}`);
}

function parseWireEco(line) {
  const m = String(line).trim().match(/^E\s*=\s*(\d+)/i);
  if (!m) return null;
  return Number(m[1]) !== 0;
}

async function loadEcoRadio() {
  const el = $("ecoRadio");
  if (!el || !writer) return;
  clearCdcForCmd();
  await writeLine("E?");
  const line = await readUntil((l) => /^E=/.test(l.trim()), 1500);
  const on = line && parseWireEco(line);
  if (on == null) {
    log("射频省电读取失败");
    return;
  }
  el.checked = on;
  log(on ? "射频省电：开" : "射频省电：关");
  syncEcoIdleUi();
}

async function sendEcoRadio(on) {
  if (!writer) return;
  clearCdcForCmd();
  await writeLine(on ? "E 1" : "E 0");
  const line = await readUntil(
    (l) => l.includes("E ok") || l.includes("E err") || /^E=/.test(l.trim()),
    1500
  );
  if (line && line.includes("err")) {
    log("射频省电设置失败");
    return;
  }
  const reported = line && parseWireEco(line);
  const el = $("ecoRadio");
  if (el && reported != null) el.checked = reported;
  const note = line && line.includes("no peer") ? "（手持未连接，已记在接收端）" : "";
  log(`射频省电：${(el && el.checked) || on ? "开" : "关"}${note}`);
  syncEcoIdleUi();
}

async function sendBacklight(duty) {
  if (!writer) return;
  const want = Math.max(0, Math.min(255, duty | 0));
  if (blSending) {
    blPending = want;
    return;
  }
  blSending = true;
  try {
    let next = want;
    while (next != null) {
      const d = next;
      next = null;
      clearCdcForCmd();
      await writeLine(`B ${d}`);
      const line = await readUntil(
        (l) => l.includes("B ok") || l.includes("B err") || /^B=/.test(l.trim()),
        1500
      );
      if (line && line.includes("err")) {
        log("背光设置失败");
        break;
      }
      /* Prefer the value we asked for — don't snap UI to a stale reply mid-drag. */
      if (blPending != null) {
        next = blPending;
        blPending = null;
        continue;
      }
      if (blDragging || blTimer) {
        /* User moved again; keep blDuty as the live UI value. */
        break;
      }
      let reported = line && parseWireBl(line);
      if (reported == null) {
        const blLine = await readUntil((l) => /^B=/.test(l.trim()), 400);
        reported = blLine && parseWireBl(blLine);
      }
      /* Only adopt device value if it matches what we sent (or no parse). */
      if (reported == null || reported === d) {
        blDuty = d;
      } else if (Math.abs(reported - blDuty) <= 1) {
        blDuty = reported;
      }
      /* else: keep blDuty (user intent); device will catch up on next send */
      renderBl();
      const note = line && line.includes("no peer") ? "（手持未连接，已记在接收端）" : "";
      log(`背光 ${dutyToPercent(blDuty)}%${note}`);
      if (blPending != null) {
        next = blPending;
        blPending = null;
      }
    }
  } finally {
    blSending = false;
    if (blPending != null && !blDragging) {
      const q = blPending;
      blPending = null;
      sendBacklight(q).catch((e) => log(String(e)));
    }
  }
}

function scheduleBacklight(pct) {
  blDuty = percentToDuty(pct);
  /* Update label + preview only — do not rewrite range.value while dragging. */
  const label = $("blValue");
  if (label) label.textContent = `${Math.max(0, Math.min(100, Number(pct) || 0))}%`;
  const screen = $("deviceScreen");
  if (screen) screen.style.setProperty("--bl", String(Math.max(0, Math.min(1, blDuty / 255))));
  if (blTimer) clearTimeout(blTimer);
  blTimer = setTimeout(() => {
    blTimer = null;
    sendBacklight(blDuty).catch((e) => log(String(e)));
  }, 180);
}

async function openAndInit(selectedPort) {
  port = selectedPort;
  await port.open({ baudRate: 115200, bufferSize: 256 });
  reader = port.readable.getReader();
  writer = port.writable.getWriter();
  readBuf = "";
  cdcResetSplit();
  setConnected(true);
  /* Port chooser just closed; don't leave focus on 断开. */
  focusAfterConnect();
  pumpRead();
  await new Promise((r) => setTimeout(r, 200));

  log("已连接，正在授时…");
  try {
    await syncTimeToDevice();
  } catch (e) {
    log(`授时跳过：${e.message || e}`);
  }

  log("正在读取映射…");
  try {
    clearCdcForCmd();
    await writeLine("K?");
    const line = await readUntil((l) => l.startsWith("K=") || l.startsWith("K "), 2500);
    const parsed = line && parseWireMap(line);
    if (parsed) {
      map = parsed;
      stickyMods = map[focusSlot]?.modifiers || 0;
      render();
      log(`已读取 ${line.trim()}`);
    } else {
      log("已连接，但未读到映射（可点「从设备读取」）。");
    }
  } catch (e) {
    log(`读映射失败：${e.message || e}`);
  }

  try {
    await loadBacklight();
  } catch (_) { /* optional */ }
  try {
    await loadIdleBlank();
  } catch (_) { /* optional */ }
  try {
    await loadEcoRadio();
  } catch (_) { /* optional */ }
  try {
    const st = await loadStatus();
    if (st) {
      log(`状态：${st.linked ? "手持在线" : "手持离线"} · 电量 ${st.battery}%`);
    }
  } catch (_) { /* optional */ }
  startStatusPoll();
  /* Again after async work — some browsers restore focus to the opener button. */
  focusAfterConnect();
}

function secureContextHint() {
  const origin = location.origin;
  if (location.protocol === "file:") {
    return "不能用 file://。请启动服务：./tools/serve_keymap.sh  或  python3 -m http.server 8766";
  }
  if (location.hostname === "localhost" || location.hostname === "127.0.0.1") {
    return "请用 http://localhost:8766 打开。";
  }
  /* LAN HTTP — browser blocks Web Serial unless treated as secure */
  return (
    `Web Serial 需要安全上下文，局域网纯 HTTP（${origin}）默认不可用。` +
    `可选：① ./tools/serve_keymap.sh 用 HTTPS 打开；` +
    `② Chrome 打开 chrome://flags/#unsafely-treat-insecure-origin-as-secure ，填入 ${origin} 后重启浏览器。`
  );
}

async function connect({ forcePick = false } = {}) {
  if (port && !forcePick) {
    /* Old single-button toggle — keep safe no-op; disconnect is its own button. */
    return;
  }
  if (port && forcePick) {
    await disconnect({ silent: true });
  }
  if (!window.isSecureContext) {
    log(secureContextHint());
    return;
  }
  if (!("serial" in navigator)) {
    log("需要 Chrome / Edge。若已是 HTTPS 仍无串口，请换最新 Chrome/Edge。");
    return;
  }
  try {
    const filters = [{ usbVendorId: 0x303a }]; /* Espressif / 知言 */
    let selected = null;
    if (!forcePick) {
      const known = await navigator.serial.getPorts();
      selected = known.find((p) => {
        const info = p.getInfo?.() || {};
        return info.usbVendorId === 0x303a;
      }) || null;
      if (selected) log("使用已授权的知言串口…");
    }
    if (!selected) {
      log("请选择 Zhiyan Receiver（usbmodem…）");
      selected = await navigator.serial.requestPort({ filters });
    }
    /* Dialog closed: blur opener before UI flips to 断开. */
    $("btnConnect")?.blur();
    if (document.activeElement && typeof document.activeElement.blur === "function") {
      document.activeElement.blur();
    }
    try {
      await openAndInit(selected);
    } catch (e) {
      /* Stale authorized port — ask user to pick again */
      await disconnect({ silent: true });
      if (!forcePick && e?.name !== "NotFoundError") {
        log("自动重连失败，请手动选择串口…");
        selected = await navigator.serial.requestPort({ filters });
        $("btnConnect")?.blur();
        document.activeElement?.blur?.();
        await openAndInit(selected);
      } else {
        throw e;
      }
    }
  } catch (e) {
    const name = e?.name || "";
    const msg = e?.message || String(e);
    await disconnect({ silent: true });
    if (name === "NotFoundError") {
      log("已取消选择串口。若列表为空：确认系统里已有 Zhiyan Receiver，并用 localhost 打开页面。");
    } else if (name === "NetworkError" || /busy|in use|failed to open/i.test(msg)) {
      log("串口打开失败（可能被占用）。关掉其他网页标签 / 串口监视器后重试。");
    } else {
      log(`连接失败：${name ? name + " — " : ""}${msg}`);
    }
  }
}

async function disconnect({ silent = false } = {}) {
  otaOnDisconnect();
  stopStatusPoll();
  try { reader?.releaseLock(); } catch (_) {}
  try { writer?.releaseLock(); } catch (_) {}
  try { await port?.close(); } catch (_) {}
  reader = writer = port = null;
  for (const s of KEY_ID_TO_SLOT) {
    hwDown[s] = false;
    uiDown[s] = false;
  }
  syncKeyCaps();
  lcdUnix = 0;
  lcdUnixAt = 0;
  setConnected(false);
  if (!silent) log("已断开");
}

/* ============================== 固件升级（OTA） ==============================
 * 串口帧契约见 docs/OTA_DESIGN.md §4：
 *   0xA5 0x5A | type | len(LE u16) | payload | crc16
 *   crc16 = CCITT-FALSE(poly 0x1021 / init 0xFFFF)，覆盖 type + len + payload，全小端
 * 与接收端约定的流控是「发一块、等这块的 ACK、再发下一块」：接收端没有大缓冲，
 * 它必须把那 4 KB 拆成 18 个 ESP-NOW 包发完、等手持端写 flash 才回 ACK。
 * 所以这里绝不能为了快而预发多块 —— 背压就是可靠性本身。
 *
 * 联调时要和接收端对齐的三处细节（文档 §4 没写死，这里是 web 侧的取值）：
 *   1. CHUNK 的 ACK 必须回**同一个 seq**；ack 超时给 8 s（见下方超时说明）。
 *   2. status=0 表示写成功；status=1 表示「这一块重来」——按本节需求约定；
 *      若接收端实际语义不同，改这里的重发判定即可，不必动帧格式。
 *   3. FINISH 的最终 ACK 的 seq 约定为**总块数**（totalBlocks），
 *      这样迟到的块 ACK 不会冒充最终结论（见 handleOtaFrame 的说明）。
 */

const OTA_BLOCK = 4096; /* 与接收端 block_size 一致；超过 ESP-NOW 缓冲能力会掉块 */
const OTA_MAX_IMAGE = 0x300000; /* 手持 ota_0 分区容量，见 OTA_DESIGN §2 */
const OTA_MAX_RETRY = 3; /* 同一块最多发 3 次（首次 + 2 次重发）＝ 设计文档的「最多 3 次」 */
const OTA_T_START = 0x01;
const OTA_T_CHUNK = 0x02;
const OTA_T_FINISH = 0x03;
const OTA_T_ABORT = 0x04;
const OTA_T_ACK = 0x81;
const OTA_T_STAT = 0x82;
/* ===================== 三端等待预算（web > 接收端 > 手持端） =====================
 * 流控是「发一块、等这块的 ACK、再发下一块」。CHUNK 的 ACK 不是「一块传完就回」：
 * 接收端要拆 18 个 ESP-NOW 包、按自己的超时重发、还要等手持端写 flash 才回。
 * web 等不足这个预算就会误判超时、重发同一 seq；而接收端对已确认块的重复 CHUNK
 * 只能丢弃，几轮下来整次会话会被它判死。START 同理：它要等 esp_ota_begin 擦除，
 * 原来只等 5 s，擦除稍慢就抛"接收端没有回 ACK"并 ABORT，与接收端仍在等待的状态
 * 互相打架 —— 表现正是"刚开始升级就失败"。
 *
 * 核算式（每个 web 预算 = 接收端预算 + 余量，余量硬下限 OTA_MARGIN_MIN = 1 s，
 * 契约 docs/OTA_STABILITY_CONTRACT.md §5.5 要求所有等待都有绝对 deadline）：
 *   接收端预算           取值                     web 预算            余量
 *   BEGIN（含 3 次重试）  20000                    25000               5000
 *   单块（时间闸门）       6000（OTA_BLOCK_BUDGET_MS，A2 维护）  8000    2000
 *   FINISH（END+INFO）   16000                    30000              14000
 * 注意：不能用 "3 × 1500 + 15 × 100" 去推单块预算 —— 那个式子漏了发送时间，
 * 单包最坏 370 ms × 18 包 × 3 轮 ≈ 20 s，会倒挂。
 * 任何一端改这些数字都必须重算这张表；otaAssertBudgets() 会在页面初始化时按同样
 * 公式核对另一头万一有人只改了一边，差额不足就直接打到调试页。
 */
const OTA_RX_BEGIN_BUDGET = 20000; /* 接收端 BEGIN 最坏预算（A2 侧算出来的 3×8 s 级） */
const OTA_RX_BLOCK_BUDGET = 6000; /* 接收端单块时间闸门 OTA_BLOCK_BUDGET_MS（A2 维护） */
const OTA_RX_FINISH_BUDGET = 16000; /* 接收端 FINISH：END 8 s + INFO 2 s + 6 s */
const OTA_MARGIN_MIN = 1000; /* 余量硬下限：接收端还在重试时 web 绝不能先弃权 */
const OTA_START_TIMEOUT = 25000;
const OTA_ACK_TIMEOUT = 8000;
const OTA_FINISH_TIMEOUT = 30000;

/* 等待结果里的本地哨兵：其余数字都是接收端给的 status（0=OK, 1=重试） */
const OTA_WAIT_TIMEOUT = -1;
const OTA_WAIT_ABORTED = -2;
/** 接收端自己报的会话状态从 receiving/verifying 跳回 idle：它丢了这次会话。 */
const OTA_WAIT_DEVICE_RESET = -3;

/* ============================ 失败分类 ============================
 * 只显示"升级失败"等于把三端、四步的区别全抹平，现场无法定位。每个 kind 都必须
 * 对应**观察到的证据**，不许凭空猜设备状态：
 *   START_TIMEOUT          等 ACK(0) 等满 25 s（接收端没收到 START，或擦除超预算）
 *   ACK_TIMEOUT            某块第 N 次等待 ACK(seq) 等满 8 s
 *   FINISH_TIMEOUT         FINISH 后 30 s 没有最终 ACK(totalBlocks)
 *   DEVICE_BUSY            START 被 status≠0 拒绝，且 STAT.state≠0（已有会话在跑）
 *   CHUNK_RETRY_EXHAUSTED  同一 seq 发满 3 次仍没拿到 status=0
 *   DEVICE_FAIL            接收端明确回 status≠0/1（校验失败、状态不对等）
 *   ABORT_REQUESTED        用户点了取消
 *   PORT_DISCONNECTED      串口没了（拔线 / 端口被抢 / 用户断开）
 *   DEVICE_REBOOT          设备从 USB 上消失，或 STAT.state 跳回 idle（接收端重启）
 *   LOCAL_ERROR            浏览器侧异常（文件读失败、写串口 reject 等）
 */
const OTA_ERR = {
  START_TIMEOUT: "START_TIMEOUT",
  ACK_TIMEOUT: "CHUNK_ACK_TIMEOUT",
  FINISH_TIMEOUT: "FINISH_TIMEOUT",
  BUSY: "DEVICE_BUSY",
  RETRY_EXHAUSTED: "CHUNK_RETRY_EXHAUSTED",
  DEVICE_FAIL: "DEVICE_REPORTS_FAIL",
  ABORT: "ABORT_REQUESTED",
  DISCONNECTED: "PORT_DISCONNECTED",
  REBOOT: "DEVICE_REBOOT_DETECTED",
  LOCAL: "LOCAL_ERROR",
};

const OTA_ERR_LABEL = {
  START_TIMEOUT: "START 超时",
  CHUNK_ACK_TIMEOUT: "块 ACK 超时",
  FINISH_TIMEOUT: "FINISH 超时",
  DEVICE_BUSY: "设备忙（已有会话）",
  CHUNK_RETRY_EXHAUSTED: "相同 seq 重发次数用尽",
  DEVICE_REPORTS_FAIL: "设备报失败",
  ABORT_REQUESTED: "已取消",
  PORT_DISCONNECTED: "串口断开",
  DEVICE_REBOOT_DETECTED: "设备重启",
  LOCAL_ERROR: "本地错误",
};

function otaFail(kind, detail) {
  const err = new Error(detail || OTA_ERR_LABEL[kind] || String(kind));
  err.kind = kind || OTA_ERR.LOCAL;
  return err;
}

/** 把任意异常收敛成 {kind, label, detail, text}：UI、日志、调试页共用一份口径。 */
function otaDescribeError(e) {
  const kind = (e && e.kind) || OTA_ERR.LOCAL;
  const label = OTA_ERR_LABEL[kind] || kind;
  const detail = e && e.message ? String(e.message) : "";
  return {
    kind,
    label,
    detail,
    text: `${label}（${kind}）${detail ? " · " + detail : ""}`,
  };
}

/** 按同样公式核对 web 与接收端的预算差：只报不改，改哪头都要人来判断。 */
function otaAssertBudgets() {
  const rows = [
    ["START", OTA_START_TIMEOUT, OTA_RX_BEGIN_BUDGET],
    ["块 ACK", OTA_ACK_TIMEOUT, OTA_RX_BLOCK_BUDGET],
    ["FINISH", OTA_FINISH_TIMEOUT, OTA_RX_FINISH_BUDGET],
  ];
  for (const [name, web, rx] of rows) {
    if (web - rx < OTA_MARGIN_MIN) {
      dbgPush(
        "error",
        `等待预算倒挂：${name} web=${web} ms，接收端=${rx} ms，余量 ${web - rx} ms < ${OTA_MARGIN_MIN} ms`
      );
    }
  }
}

/** CRC32 IEEE（反射多项式 0xEDB88320，init/final 取反）——与接收端/手持端同算法。
 *  用查表：整包 1.6 MB 要算一遍，实时计算要多花一个数量级的 CPU 时间。 */
let crc32Table = null;
function crc32Of(bytes) {
  if (!crc32Table) {
    crc32Table = new Uint32Array(256);
    for (let i = 0; i < 256; i++) {
      let c = i;
      for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1;
      crc32Table[i] = c >>> 0;
    }
  }
  let crc = 0xffffffff;
  for (let i = 0; i < bytes.length; i++) {
    crc = crc32Table[(crc ^ bytes[i]) & 0xff] ^ (crc >>> 8);
  }
  return (crc ^ 0xffffffff) >>> 0;
}

/** CRC16-CCITT-FALSE：poly 0x1021 / init 0xFFFF / 不反射 / 不异或输出。
 *  与 firmware/components/common/src/vk_protocol.c 的 vk_crc16 等价
 *  （标准向量 "123456789" → 0x29B1）。帧长只有几字节，逐位算足够。 */
function crc16Of(bytes) {
  let crc = 0xffff;
  for (let i = 0; i < bytes.length; i++) {
    crc ^= (bytes[i] & 0xff) << 8;
    for (let b = 0; b < 8; b++) {
      crc = crc & 0x8000 ? ((crc << 1) ^ 0x1021) & 0xffff : (crc << 1) & 0xffff;
    }
  }
  return crc & 0xffff;
}

/** 组帧。crc16 覆盖 type + len + payload，所以从 frame[2] 算到 payload 末尾。 */
function buildOtaFrame(type, payload) {
  const len = payload ? payload.length : 0;
  const frame = new Uint8Array(2 + 3 + len + 2);
  frame[0] = OTA_MAGIC0;
  frame[1] = OTA_MAGIC1;
  frame[2] = type & 0xff;
  frame[3] = len & 0xff;
  frame[4] = (len >> 8) & 0xff;
  if (len) frame.set(payload, 5);
  const crc = crc16Of(frame.subarray(2, 5 + len));
  frame[5 + len] = crc & 0xff;
  frame[6 + len] = (crc >> 8) & 0xff;
  return frame;
}

const ota = {
  file: null,
  running: false,
  /** 用户点了取消 / 串口断了：主循环每一处 await 之后都要看这个标志。 */
  cancelFlag: false,
  abortSent: false,
  total: 0,
  crc32: 0,
  totalBlocks: 0,
  ackedBytes: 0,
  retries: 0,
  speedKbs: 0,
  lastBytes: 0,
  lastAt: 0,
  startedAt: 0,
  /** key = `seq:N` → { resolve, timer }；ACK 只解同一个号的等待者，绝不跨号认领。 */
  waiters: new Map(),
  /** 所有串口帧的写串行链（见 otaWriteFrame）。 */
  writeChain: Promise.resolve(),
  /** 同一 seq 出现第二个等待者的次数（诊断用，正常应为 0）。 */
  dupWaiters: 0,
  /** 最近一帧 STAT：{ sent, acked, state, len, cdc, radio, raw }；扩展字段缺失为 null */
  stat: null,
  rxBadFrames: 0,
  /** 这次会话的失败原因（OTA_ERR.*），由 cancel / 断线 / 状态跳变写入。 */
  failKind: null,
  /** FINISH 帧已经写出去：此后不允许再发 ABORT（会把已写完的镜像中途废掉）。 */
  finishInFlight: false,
  /** 端口没了：新挂的等待者立刻拿 ABORTED，不再空等超时。 */
  sessionDead: false,
  /** 至少见过一次 STAT.state = receiving/verifying（"状态跳回 idle"才算重启证据）。 */
  statSeenLive: false,
  /** 收到过、但没有对应等待者的 ACK 数（迟到/重复，诊断用）。 */
  strayAcks: 0,
};

function otaSleep(ms) {
  return new Promise((r) => setTimeout(r, ms));
}

/** ACK 的等待键：一律按 seq 编号，连 FINISH 的最终确认也用它自己的 seq。
 *  统一在这里拼，避免调用处一个写数字一个写字符串（那样永远等不到 ACK）。 */
function otaAckKey(seq) {
  return `seq:${seq | 0}`;
}

/** 等某个 ACK。resolve 值：0/1/其它 status，或 OTA_WAIT_TIMEOUT / OTA_WAIT_ABORTED /
 *  OTA_WAIT_DEVICE_RESET。定时器在 resolve 时清掉，避免上传结束后还留一堆待触发的 timeout。
 *
 *  同一个 seq 不允许有第二个未完成的等待者：
 *  旧实现直接 set() 覆盖，前一个 Promise 就永远悬着（它的 timeout 到时只会
 *  delete 掉**新**等待者的 key，两个都拿不到结果）。重发同一块时必然踩到这条，
 *  表现是"界面卡在等 ACK，设备其实早就回过了"。这里先结掉旧的再挂新的。
 *
 *  端口已经没了（sessionDead）时立刻返回 ABORTED：否则断线后新挂的等待者会
 *  挂满整个超时预算 —— 那就是"断线后残留 Promise"的另一半。 */
function otaWaitAck(seq, ms) {
  if (ota.sessionDead) {
    return Promise.resolve(OTA_WAIT_ABORTED);
  }
  const key = otaAckKey(seq);
  const prev = ota.waiters.get(key);
  if (prev) {
    clearTimeout(prev.timer);
    ota.waiters.delete(key);
    ota.dupWaiters = (ota.dupWaiters || 0) + 1;
    prev.resolve(OTA_WAIT_ABORTED);
  }
  return new Promise((resolve) => {
    const timer = setTimeout(() => {
      ota.waiters.delete(key);
      resolve(OTA_WAIT_TIMEOUT);
    }, ms);
    ota.waiters.set(key, { resolve, timer });
  });
}

/** 结掉某个 seq 的等待者（写串口失败时用，避免残留一个空等满预算的定时器）。 */
function otaDropWaiter(seq, value) {
  const key = otaAckKey(seq);
  const w = ota.waiters.get(key);
  if (!w) return;
  clearTimeout(w.timer);
  ota.waiters.delete(key);
  w.resolve(value);
}

function otaReleaseWaiters(value) {
  for (const [, w] of ota.waiters) {
    clearTimeout(w.timer);
    w.resolve(value);
  }
  ota.waiters.clear();
}


/**
 * 写一帧到串口。
 *
 * 所有帧都串到同一条 Promise 链上：取消（ABORT）和收尾（FINISH）可能在同一时刻
 * 被触发（用户点取消的那一瞬间主循环刚好发 FINISH），两条 write 并发会让接收端
 * 收到交错的字节流 —— 组帧状态机只能判 CRC 错，双方各自等超时。
 * 串行化之后，谁先谁后是确定的：要么 ABORT 在 FINISH 之后（接收端已经 DONE，
 * ABORT 被幂等忽略），要么 FINISH 根本没发出去。
 */
function otaWriteFrame(type, payload) {
  if (!writer) return Promise.reject(otaFail(OTA_ERR.DISCONNECTED, "串口已断开"));
  const frame = buildOtaFrame(type, payload);
  const next = ota.writeChain.then(() => writer.write(frame));
  ota.writeChain = next.catch(() => {});
  return next;
}

/**
 * 发一帧并等它的 ACK。返回值 = status 或三个哨兵之一。
 *
 * 顺序是「先挂等待者、再写帧」：ACK 有可能在 write 的 promise 结算前就回来，
 * 顺序反过来会白等一个完整超时。反过来的代价是：write 失败时刚挂的等待者没人
 * 认领 —— 所以这里在 catch 里显式把它结掉，而不是留给超时定时器（断线后残留
 * Promise 就是这么来的）。
 */
async function otaSendAndWait(type, payload, seq, ms) {
  const wait = otaWaitAck(seq, ms);
  try {
    await otaWriteFrame(type, payload);
  } catch (e) {
    otaDropWaiter(seq, OTA_WAIT_ABORTED);
    throw otaFail(OTA_ERR.DISCONNECTED, `写串口失败：${e?.message || e}`);
  }
  return await wait;
}

/** ABORT 幂等：取消时先发一次，catch 里兜底再调用一次也不会重复发。
 *  FINISH 已在途时**不**发：接收端此刻在等手持端整包校验，ABORT 会把一个
 *  已经写完、CRC 已经对的镜像中途废掉（这是"取消和 FINISH 交叉"最坏的一种）。 */
async function otaSendAbort() {
  if (!writer || ota.abortSent || ota.finishInFlight) return;
  ota.abortSent = true;
  try {
    await otaWriteFrame(OTA_T_ABORT, null);
  } catch (_) {
    /* 端口可能已经没了 —— 接收端有自己的 5 s 无数据超时兜底 */
  }
}

/* 接收端 ota_relay.c 的 ota_blk_result_t（A2 维护）：status 只有 0/1，块失败的原因
 * 靠这个字节单独上报。值顺序与固件枚举一一对应，改了要两边一起改。 */
const OTA_BLK_LABEL = {
  0: "手持端已确认",
  1: "接收端单块预算耗尽",
  2: "无线提交失败",
  3: "手持端没回 ACK",
  4: "手持端明确 FAIL",
  5: "手持端 BUSY 卡死",
  6: "手持端反复要求重传",
  7: "BEGIN 阶段未确认（擦除/应答）", // 与接收端 ota_blk_result_t 的 7 对齐
};

/**
 * STAT 载荷兼容解析（全小端）。短包 = 旧格式，长包 = 带扩展；字段缺失一律 null，
 * 绝不当错误处理 —— 接收端和网页不一定是同一次编译。
 *
 *   +0  sent  u32   +4  acked u32   +8  state u8      旧格式，共 9 B
 *   +9  blkResult u8   （ota_blk_result_t，最近一次块失败原因；0 = 还没失败过）
 *   +10 flags    u8     bit0 legacy（手持端从不回带 gen，代数校验降级）
 *                       bit1 连续失败 ≥ 2 块   bit2 无线 TX 处于 FAULT
 *   +11 保留     0
 *   ---- 以下为"若继续追加才有"的预留段（按长度探测，没有就是 null）----
 *   +12 cdc.queued/sent/dropped/shortWrites/lockTimeouts 5×u32（契约 §3）
 *   +32 radio.* 12×u32（契约 §1 rx_tx_stats_t，lastErr 为 i32）
 *
 * 注意 blkResult 是"接收端最近一次上报的块结论"，不保证正好属于当前这块
 * （接收端只在成功块计数到点和连续失败时才补发 STAT）。所以它只用来做**线索**，
 * 不用来判断某一块的成败 —— 块的成败只认 ACK(seq, status)。
 */
function otaParseStat(payload) {
  const n = payload.byteLength;
  if (n < 9) return null;
  const dv = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
  const u8 = (off) => (n > off ? payload[off] : null);
  const u32 = (off) => (n >= off + 4 ? dv.getUint32(off, true) : null);
  const i32 = (off) => (n >= off + 4 ? dv.getInt32(off, true) : null);
  const flags = u8(10);
  const st = {
    sent: dv.getUint32(0, true),
    acked: dv.getUint32(4, true),
    state: payload[8],
    len: n,
    blkResult: u8(9),
    flags,
    legacy: flags != null && (flags & 0x01) !== 0,
    blkFailStreak: flags != null && (flags & 0x02) !== 0,
    txFault: flags != null && (flags & 0x04) !== 0,
    cdc: null,
    radio: null,
    raw: payload.slice(),
  };
  if (n >= 32) {
    st.cdc = {
      queued: u32(12),
      sent: u32(16),
      dropped: u32(20),
      shortWrites: u32(24),
      lockTimeouts: u32(28),
    };
  }
  if (n >= 80) {
    st.radio = {
      submitted: u32(32),
      cbOk: u32(36),
      cbFail: u32(40),
      nomem: u32(44),
      slotTimeout: u32(48),
      cbLost: u32(52),
      droppedLowprio: u32(56),
      inflight: u32(60),
      peakInflight: u32(64),
      lastErr: i32(68),
      maxWaitUs: u32(72),
      modeInflight: u32(76),
    };
  }
  return st;
}

/** 把最近一帧 STAT 压成一句人能读的线索，贴在失败原因后面（没有就空串）。 */
function otaStatHint() {
  const s = ota.stat;
  if (!s) return "";
  const bits = [];
  /* blkResult = 0 表示"还没失败过"，对一次失败来说是没有信息量的，别写进去 */
  if (s.blkResult) {
    bits.push(`接收端最近块结论=${OTA_BLK_LABEL[s.blkResult] || s.blkResult}`);
  }
  if (s.blkFailStreak) bits.push("连续失败≥2 块");
  if (s.txFault) bits.push("无线 TX 处于 FAULT");
  if (s.legacy) bits.push("手持端代数校验降级");
  if (s.cdc && s.cdc.dropped) bits.push(`CDC 丢帧 累计${s.cdc.dropped}`);
  return bits.join("，");
}


/** 接收方向组帧完成后进这里（由 cdcFeed 调用）。 */
function handleOtaFrame(type, payload) {
  if (type === OTA_T_ACK && payload.length >= 3) {
    const seq = payload[0] | (payload[1] << 8);
    const status = payload[2];
    /* 严格按 seq 匹配，不做「任意 ACK 都算最终确认」的兜底：
       接收端在非接收态会对重复 CHUNK 回 ACK(seq, FAIL/其它)，那种帧如果被当成
       FINISH 的结论，就会把一次失败的块传输误报成「升级完成」。 */
    const key = otaAckKey(seq);
    const w = ota.waiters.get(key);
    if (!w) {
      /* 迟到的重复 ACK：丢掉，不能影响下一块。只记诊断，不当失败。 */
      if (ota.running) {
        ota.strayAcks++;
        dbgPush("error", `收到 ACK(seq=${seq}, status=${status})，但没有在等这个号`);
      }
      return;
    }
    clearTimeout(w.timer);
    ota.waiters.delete(key);
    w.resolve(status);
    return;
  }
  if (type === OTA_T_STAT) {
    const st = otaParseStat(payload);
    if (!st) {
      ota.rxBadFrames++;
      dbgPush("error", `STAT 载荷只有 ${payload.length} B（至少 9 B），按坏帧丢弃`);
      return;
    }
    const prevDropped = ota.stat && ota.stat.cdc ? ota.stat.cdc.dropped : null;
    ota.stat = st;
    if (st.state === 1 || st.state === 2) ota.statSeenLive = true;
    /* 接收端自己上报的 CDC 丢帧增长：这是"ACK 迟迟不来"最直接的解释证据。 */
    if (st.cdc && prevDropped != null && st.cdc.dropped > prevDropped) {
      dbgPush(
        "error",
        `接收端 CDC 丢帧 +${st.cdc.dropped - prevDropped}（累计 ${st.cdc.dropped}` +
          `，short=${st.cdc.shortWrites}，lock=${st.cdc.lockTimeouts}）`
      );
    }
    /* 状态跳变 = 接收端丢了这次会话（重启 / 被 ABORT / 被新 START 抢占）。
       只有"我们自己见过 receiving/verifying"之后才算证据，避免开局 state=0 误判；
       我们自己发的 ABORT 也会让它回 idle，所以那种情况不算。 */
    if (ota.running && !ota.finishInFlight && !ota.abortSent && ota.statSeenLive && st.state === 0) {
      ota.failKind = OTA_ERR.REBOOT;
      /* 两个出口都要按：等待中的那块由 DEVICE_RESET 立刻唤醒；如果这一帧正好落在
         两块之间（没人登记等待者），靠 cancelFlag 让主循环在下一块开头就停手 ——
         否则它会继续发下一块，再白等满 3 个 ACK 超时才报"块超时"，把真正的原因埋掉。 */
      ota.cancelFlag = true;
      otaReleaseWaiters(OTA_WAIT_DEVICE_RESET);
      dbgPush("error", "STAT.state 从 receiving/verifying 跳回 idle：接收端会话已丢失");
    }
    return;
  }
  /* 未知 type：忽略。可能是接收端未来加的字段，不该因为它中断本次升级。 */
}


/* —— 进度展示 —— */

function fmtBytes(n) {
  const b = Math.max(0, Number(n) || 0);
  if (b < 1024) return `${b} B`;
  if (b < 1024 * 1024) return `${(b / 1024).toFixed(1)} KB`;
  return `${(b / 1024 / 1024).toFixed(2)} MB`;
}

function fmtDuration(sec) {
  const s = Math.max(0, Math.round(Number(sec) || 0));
  if (s < 60) return `${s} 秒`;
  const m = Math.floor(s / 60);
  return `${m} 分 ${String(s % 60).padStart(2, "0")} 秒`;
}

function otaSetLine(text, kind) {
  const el = $("otaLine");
  if (!el) return;
  el.textContent = text;
  el.classList.toggle("error", kind === "error");
  el.classList.toggle("ok", kind === "ok");
}

function otaRenderProgress() {
  const pct = ota.total ? Math.min(100, (ota.ackedBytes / ota.total) * 100) : 0;
  const fill = $("otaBarFill");
  if (fill) fill.style.width = `${pct.toFixed(1)}%`;
  const bar = $("otaBar");
  if (bar) bar.setAttribute("aria-valuenow", String(Math.round(pct)));
  const pctEl = $("otaPercent");
  if (pctEl) pctEl.textContent = `${pct >= 100 ? "100" : pct.toFixed(1)}%`;

  /* 速度用指数滑动平均：单块里含重传会让瞬时值跳一下，平均之后才像「速度」。
     起点在 START 握手之后，否则算进去的是 CRC32 计算时间。 */
  const now = performance.now();
  if (ota.running && ota.lastAt) {
    const dt = (now - ota.lastAt) / 1000;
    const db = ota.ackedBytes - ota.lastBytes;
    if (dt > 0.05 && db > 0) {
      const inst = db / dt / 1024;
      ota.speedKbs = ota.speedKbs ? ota.speedKbs * 0.7 + inst * 0.3 : inst;
      ota.lastBytes = ota.ackedBytes;
      ota.lastAt = now;
    }
  }
  const speedEl = $("otaSpeed");
  if (speedEl) speedEl.textContent = `${ota.speedKbs.toFixed(1)} KB/s`;

  const etaEl = $("otaEta");
  if (etaEl) {
    const left = ota.total - ota.ackedBytes;
    if (!ota.running || !left || !(ota.speedKbs > 0.01)) {
      etaEl.textContent = ota.running ? "剩余 —" : left === 0 && ota.total ? "剩余 0 秒" : "剩余 —";
    } else {
      etaEl.textContent = `剩余 ${fmtDuration(left / 1024 / ota.speedKbs)}`;
    }
  }
  const box = document.querySelector(".ota-progress");
  if (box) box.classList.toggle("done", !ota.running && !!ota.total && ota.ackedBytes >= ota.total);
}

/* —— 与串口占用互斥 —— */

/** 上传期间码住所有会写串口的控件。为什么不禁用整套 UI：改键位只动本地状态，
 *  不写串口（要用户再点「保存到设备」），没理由一起关掉。 */
const OTA_LOCKED_IDS = ["btnLoad", "btnSave", "btnReset", "blRange", "idleBlank", "ecoRadio"];

function setOtaBusy(on) {
  if (on) {
    for (const id of OTA_LOCKED_IDS) {
      const el = $(id);
      if (el) el.disabled = true;
    }
  } else {
    /* 交给 setConnected 按当前连接状态重算所有控件的可用性，避免这里硬编码第二套规则 */
    setConnected(!!writer);
  }
  otaSyncButtons();
}

/** 连接状态、文件、上下文中任一变化后都要刷一次按钮和提示语。 */
function otaSyncButtons() {
  const startBtn = $("otaStart");
  if (!startBtn) return;
  const connected = !!writer;
  startBtn.disabled = !connected || ota.running || !ota.file;
  const cancelBtn = $("otaCancel");
  if (cancelBtn) cancelBtn.disabled = !ota.running || ota.cancelFlag;
  const fileEl = $("otaFile");
  if (fileEl) fileEl.disabled = ota.running;
  const verEl = $("otaVersion");
  if (verEl) verEl.disabled = ota.running;
  const tip = $("otaTip");
  if (tip) {
    tip.textContent = !connected
      ? "请先连接接收端（上方「连接接收端」）。未连接时不能开始升级。"
      : ota.running
        ? "升级中：状态轮询已暂停，其它写串口的按钮已禁用。中途可「取消」，接收端会收到 ABORT。"
        : "已连接。选好 .bin 后点「开始升级」；过程中别拔线、别关页面。";
  }
}

/** 断线：把所有在等的 ACK 解掉，主循环立刻退回可重试状态。
 *
 *  kind 由现场证据决定：serial 的 disconnect 事件（设备从 USB 上消失）→ 设备重启；
 *  用户点断开 / 写失败 → 串口断开。第二次调用不再覆盖第一次的结论，否则
 *  "设备重启"会被后续的 disconnect() 降级成"串口断开"，现场就查不下去了。
 */
function otaOnDisconnect(kind) {
  const why = kind || OTA_ERR.DISCONNECTED;
  if (ota.sessionDead) {
    otaReleaseWaiters(OTA_WAIT_ABORTED);
    return;
  }
  ota.sessionDead = true;
  if (ota.running) {
    ota.cancelFlag = true;
    ota.failKind = ota.failKind || why;
    otaSetLine(
      why === OTA_ERR.REBOOT
        ? "接收端从 USB 上消失（重启或拔线）：升级已中断，重新连接后重试"
        : "串口已断开，升级中止（重新连接后可重试）",
      "error"
    );
  }
  otaReleaseWaiters(OTA_WAIT_ABORTED);
}

function otaCancel() {
  if (!ota.running) return;
  /* CANCEL 与 FINISH 交叉：FINISH 已经发出去，接收端正在等手持端整包校验。
     这时候发 ABORT 会把一个已经写完、CRC 已经对的镜像中途废掉，比"多等一会"
     糟得多。所以取消在这一刻只是"我不再催"，不改变设备侧动作。 */
  if (ota.finishInFlight) {
    otaSetLine("FINISH 已发出（整包校验中）：不发 ABORT，等设备结论");
    log("取消被忽略：FINISH 已在途，等设备最终结论");
    otaSyncButtons();
    return;
  }
  if (ota.cancelFlag) return;
  ota.cancelFlag = true;
  ota.failKind = OTA_ERR.ABORT;
  otaSetLine("正在取消…");
  /* 先解掉等待者让主循环立刻退出，再通知接收端；顺序反了会白等一个 ACK 超时 */
  otaReleaseWaiters(OTA_WAIT_ABORTED);
  otaSendAbort().catch(() => {});
  otaSyncButtons();
  log("已请求取消升级");
}

/* —— 上传主流程 ——
 * 状态机（单条 async 流程 + 一个 waiters 表，不做成回调地狱也不做成显式状态枚举）：
 *   idle ──START/ACK(0)=0──▶ sending ──每块 CHUNK/ACK=0──▶ … ──FINISH/ACK──▶ done
 *     │                        │ retry(ACK=1 或超时，≤3 次，同 seq 重发)
 *     └── 任何异常/取消/断线 ──▶ idle（发 ABORT，UI 回到可重试）
 */
async function otaUpload() {
  if (!writer) {
    otaSetLine("请先连接接收端", "error");
    return;
  }
  if (ota.running) return;
  const file = ota.file;
  if (!file) {
    otaSetLine("请先选择 .bin 固件", "error");
    return;
  }
  if (!file.size) {
    otaSetLine("固件文件是空的", "error");
    return;
  }
  if (file.size > OTA_MAX_IMAGE) {
    otaSetLine(
      `固件 ${fmtBytes(file.size)} 超过分区容量 ${fmtBytes(OTA_MAX_IMAGE)}（见 OTA_DESIGN §2）`,
      "error"
    );
    return;
  }

  const total = file.size;
  const version = Math.max(0, Math.min(0xffffffff, Math.floor(Number($("otaVersion")?.value) || 0)));
  ota.running = true;
  ota.cancelFlag = false;
  ota.abortSent = false;
  ota.failKind = null;
  ota.finishInFlight = false;
  ota.sessionDead = false;
  ota.statSeenLive = false;
  ota.strayAcks = 0;
  ota.total = total;
  ota.totalBlocks = Math.ceil(total / OTA_BLOCK);
  ota.ackedBytes = 0;
  ota.retries = 0;
  ota.speedKbs = 0;
  ota.lastBytes = 0;
  ota.lastAt = 0;
  ota.stat = null;
  ota.rxBadFrames = 0;
  ota.startedAt = performance.now();
  setOtaBusy(true);
  otaRenderProgress();
  otaSetLine("正在计算 CRC32…");

  /* 状态轮询会每 1.5 s 往串口写一条 "S?"：升级期间必须停，否则文本写和块帧交错，
     接收端解析器还要分辨上下文。cdcDrain 只读不写，继续留着不碍事。 */
  if (statusTimer) {
    clearInterval(statusTimer);
    statusTimer = null;
  }

  try {
    const buf = new Uint8Array(await file.arrayBuffer());
    const crc = crc32Of(buf);
    ota.crc32 = crc;
    if (ota.cancelFlag) throw otaFail(OTA_ERR.ABORT, "读取文件期间已取消");
    otaSetLine(`CRC32 ${crc.toString(16).padStart(8, "0").toUpperCase()} · 发送 START…`);

    /* START：total_size u32, crc32 u32, version u32, block_size u16 */
    const startPayload = new Uint8Array(14);
    const dv = new DataView(startPayload.buffer);
    dv.setUint32(0, total, true);
    dv.setUint32(4, crc, true);
    dv.setUint32(8, version, true);
    dv.setUint16(12, OTA_BLOCK, true);
    /* 文档 §6：START 的应答是 ACK(0) —— 和第一块复用同一个 seq 号，因为两者不会同时在途 */
    const st = await otaSendAndWait(OTA_T_START, startPayload, 0, OTA_START_TIMEOUT);
    if (st === OTA_WAIT_ABORTED) {
      throw otaFail(ota.failKind || OTA_ERR.ABORT, "START 阶段会话已中止");
    }
    if (st === OTA_WAIT_DEVICE_RESET) {
      throw otaFail(OTA_ERR.REBOOT, "START 阶段 STAT.state 跳回 idle（接收端重启或会话被终止）");
    }
    if (st === OTA_WAIT_TIMEOUT) {
      const hint = otaStatHint();
      throw otaFail(
        OTA_ERR.START_TIMEOUT,
        `${OTA_START_TIMEOUT / 1000} s 内没有 ACK(0)：接收端没收到 START，或擦除等待超出预算` +
          (hint ? `（${hint}）` : "")
      );
    }
    if (st !== 0) {
      /* status≠0 是"设备拒绝"。是不是"已有会话在跑"，看它自己上报的 STAT.state：
         有正在跑的会话 → 设备忙；没有 → 就是明确的失败。不猜。 */
      const busy = ota.stat && ota.stat.state !== 0;
      throw otaFail(
        busy ? OTA_ERR.BUSY : OTA_ERR.DEVICE_FAIL,
        busy
          ? `ACK(0) status=${st}，且 STAT.state=${ota.stat.state}（接收端已有会话在跑）`
          : `ACK(0) status=${st}（START 被拒绝）`
      );
    }

    /* 速度从这里开始算，前面那段是本地 CRC32 时间 */
    ota.startedAt = performance.now();
    ota.lastAt = performance.now();

    for (let seq = 0; seq < ota.totalBlocks; seq++) {
      const off = seq * OTA_BLOCK;
      const view = buf.subarray(off, Math.min(off + OTA_BLOCK, total));
      let ok = false;
      let lastKind = null;
      let lastDetail = "—";
      for (let attempt = 1; attempt <= OTA_MAX_RETRY && !ok; attempt++) {
        if (ota.cancelFlag) throw otaFail(ota.failKind || OTA_ERR.ABORT, "已取消");
        const payload = new Uint8Array(2 + view.length);
        payload[0] = seq & 0xff;
        payload[1] = (seq >> 8) & 0xff;
        payload.set(view, 2);
        /* 重发必须复用同一个 seq：接收端按 seq 认"这块是不是已经确认过"，
           换号会让它把重发当成新块，凭空再写一次 flash 并把进度推错。
         * 挂等待者/写帧的顺序在 otaSendAndWait 里已经处理好了。 */
        const ack = await otaSendAndWait(OTA_T_CHUNK, payload, seq, OTA_ACK_TIMEOUT);
        if (ack === OTA_WAIT_ABORTED) {
          throw otaFail(ota.failKind || OTA_ERR.ABORT, `第 ${seq} 块等待期间会话中止`);
        }
        if (ack === OTA_WAIT_DEVICE_RESET) {
          throw otaFail(
            OTA_ERR.REBOOT,
            `第 ${seq} 块等待期间 STAT.state 跳回 idle（接收端重启或会话被终止）`
          );
        }
        if (ack === 0) {
          ok = true;
          break;
        }
        if (ack === OTA_WAIT_TIMEOUT) {
          lastKind = OTA_ERR.ACK_TIMEOUT;
          lastDetail = `ACK(seq=${seq}) 等了 ${OTA_ACK_TIMEOUT / 1000} s 没到`;
        } else if (ack === 1) {
          /* status=1 = "这一块重来"，属于正常流控，重发同一 seq。
             原因不在 status 里：接收端把它放在 STAT 的 blkResult 字节（最近一次上报）。
             有证据就归到更具体的类别（设备忙 / 设备报失败），没有就保持"重发用尽"。 */
          const br = ota.stat ? ota.stat.blkResult : null;
          const why = br != null && OTA_BLK_LABEL[br] ? OTA_BLK_LABEL[br] : "未上报原因";
          lastDetail = `接收端要求重发（status=1 · ${why}）`;
          if (br === 5) lastKind = OTA_ERR.BUSY;
          else if (br === 4) lastKind = OTA_ERR.DEVICE_FAIL;
          else lastKind = null;
        } else {
          lastKind = OTA_ERR.DEVICE_FAIL;
          lastDetail = `接收端回 ACK(seq=${seq}, status=${ack})`;
        }
        if (attempt < OTA_MAX_RETRY) {
          ota.retries++;
          otaSetLine(`第 ${seq} 块：${lastDetail} → 第 ${attempt + 1} 次重发（同 seq）…`);
          /* 退避一下再压同一块：立刻重发往往还在同一段空中干扰里 */
          await otaSleep(80 * attempt);
        }
      }
      if (!ok) {
        /* 终局分类按"证据强度"排：设备明确说忙/失败 > 一直没回 ACK > 只说"重来"。 */
        const kind =
          lastKind === OTA_ERR.BUSY
            ? OTA_ERR.BUSY
            : lastKind === OTA_ERR.DEVICE_FAIL
              ? OTA_ERR.DEVICE_FAIL
              : lastKind === OTA_ERR.ACK_TIMEOUT
                ? OTA_ERR.ACK_TIMEOUT
                : OTA_ERR.RETRY_EXHAUSTED;
        const hint = otaStatHint();
        throw otaFail(
          kind,
          `第 ${seq} 块用同一个 seq 发了 ${OTA_MAX_RETRY} 次仍失败；最后一次：${lastDetail}` +
            (hint ? `（${hint}）` : "")
        );
      }
      /* 进度只在拿到 status=0 之后推进：ACK 超时/失败绝不能算作已传输 */
      ota.ackedBytes = off + view.length;
      otaRenderProgress();
      const line = $("otaLine");
      if (line && !ota.cancelFlag) {
        const extra = ota.retries ? ` · 重传 ${ota.retries} 次` : "";
        otaSetLine(`第 ${seq + 1}/${ota.totalBlocks} 块已确认（${fmtBytes(view.length)}）${extra}`);
      }
    }

    /* 块发完了，但用户可能正好在这一刻点了取消：那就别再发 FINISH 了 ——
       发出去就变成"接收端开始整包校验，web 却已经报取消"。 */
    if (ota.cancelFlag) throw otaFail(ota.failKind || OTA_ERR.ABORT, "发完最后一块后收到取消");

    /* FINISH 的确认 seq 约定为「总块数」（最后一块的下一号），这样迟到的块 ACK 不会
       冒充最终结论。接收端的 ACK(fin) 必须按这个号回，否则这里会超时。 */
    otaSetLine("已发完，等待手持端整包校验…");
    const finSeq = ota.totalBlocks;
    const finWait = otaWaitAck(finSeq, OTA_FINISH_TIMEOUT);
    try {
      await otaWriteFrame(OTA_T_FINISH, null);
      /* 从这里开始不允许再发 ABORT（见 otaSendAbort / otaCancel） */
      ota.finishInFlight = true;
    } catch (e) {
      otaDropWaiter(finSeq, OTA_WAIT_ABORTED);
      throw otaFail(OTA_ERR.DISCONNECTED, `FINISH 写串口失败：${e?.message || e}`);
    }
    const fin = await finWait;
    if (fin === OTA_WAIT_ABORTED) {
      throw otaFail(ota.failKind || OTA_ERR.ABORT, "FINISH 等待期间会话中止");
    }
    if (fin === OTA_WAIT_DEVICE_RESET) {
      throw otaFail(OTA_ERR.REBOOT, "FINISH 等待期间 STAT.state 跳回 idle（接收端重启或会话被终止）");
    }
    if (fin === OTA_WAIT_TIMEOUT) {
      const hint = otaStatHint();
      throw otaFail(
        OTA_ERR.FINISH_TIMEOUT,
        `FINISH 后 ${OTA_FINISH_TIMEOUT / 1000} s 没有最终 ACK(seq=${finSeq})` +
          (hint ? `（${hint}）` : "")
      );
    }
    if (fin !== 0) {
      throw otaFail(OTA_ERR.DEVICE_FAIL, `最终校验失败（ACK seq=${finSeq} status=${fin}）`);
    }

    ota.ackedBytes = total;
    ota.speedKbs = 0;
    otaRenderProgress();
    const cost = (performance.now() - ota.startedAt) / 1000;
    otaSetLine(
      `升级完成 · ${fmtBytes(total)} · 用时 ${fmtDuration(cost)} · 重传 ${ota.retries} 次` +
        ` · 手持端会自行重启`,
      "ok"
    );
    log("固件升级完成");
  } catch (e) {
    const info = otaDescribeError(e);
    const text = `升级中止 · ${info.text}`;
    otaSetLine(text, "error");
    log(text);
    dbgPush("error", text);
    /* 任何失败都告诉接收端收摊：它那边还在等下一块，不能让它挂在那儿。
       但端口已经没了（断开/重启）、或 FINISH 已在途时不能发。 */
    if (info.kind !== OTA_ERR.DISCONNECTED && info.kind !== OTA_ERR.REBOOT) {
      await otaSendAbort();
    }
  } finally {
    ota.running = false;
    ota.finishInFlight = false;
    /* 清 waiter + 定时器：任何残留的 Promise 都会在事后触发 UI 更新 */
    otaReleaseWaiters(OTA_WAIT_ABORTED);
    otaRenderProgress();
    setOtaBusy(false);
    if (writer) {
      /* 上传期间设备可能吐过文本行（比如它自己的 OTA 日志），别让它们污染下一条命令 */
      clearCdcForCmd();
      /* 收尾必须把状态轮询与 cdcDrain 接回来，否则连接看起来还活着、UI 却不刷新了 */
      startStatusPoll();
    } else {
      stopStatusPoll();
    }
  }
}

function otaPickFile(file) {
  ota.file = file || null;
  const wrap = document.querySelector(".ota-file");
  if (wrap) wrap.classList.toggle("has-file", !!ota.file);
  const nameEl = $("otaFileName");
  if (nameEl) {
    nameEl.textContent = ota.file ? `${ota.file.name} · ${fmtBytes(ota.file.size)}` : "未选择 .bin 文件";
  }
  if (ota.file && !/\.bin$/i.test(ota.file.name)) {
    otaSetLine("文件后缀不是 .bin —— 仍会按二进制原样上传，确认是固件镜像再开始", "error");
  } else if (ota.file) {
    const blocks = Math.ceil(ota.file.size / OTA_BLOCK);
    otaSetLine(`${ota.file.name} · ${fmtBytes(ota.file.size)} · ${blocks} 块（${OTA_BLOCK} B/块）`);
  } else {
    otaSetLine("等待选择固件");
  }
  ota.total = ota.file ? ota.file.size : 0;
  ota.ackedBytes = 0;
  ota.speedKbs = 0;
  otaRenderProgress();
  otaSyncButtons();
}

function otaWireUi() {
  $("otaFile")?.addEventListener("change", (e) => {
    otaPickFile(e.target.files?.[0] || null);
  });
  $("otaStart")?.addEventListener("click", () => {
    otaUpload().catch((err) => {
      const info = otaDescribeError(err);
      otaSetLine(`升级中止 · ${info.text}`, "error");
      log(info.text);
    });
  });
  $("otaCancel")?.addEventListener("click", () => otaCancel());
  /* 初始化就核对一次三端等待预算：常量被改坏（web 先于接收端弃权）会立刻出现在调试页 */
  otaAssertBudgets();
  otaSyncButtons();
  otaRenderProgress();
}

async function loadFromDevice() {
  clearCdcForCmd();
  await writeLine("K?");
  const line = await readUntil((l) => /^K[= ]/.test(l) || l.startsWith("K="));
  const parsed = line && parseWireMap(line);
  if (!parsed) {
    log("读取失败");
    return;
  }
  map = parsed;
  render();
  await loadBacklight();
  await loadIdleBlank();
  await loadEcoRadio();
  await loadStatus();
  log(`已读取 ${line.trim()}`);
}

async function saveToDevice() {
  const cmd = `K ${bindingToWire(map.voice)},${bindingToWire(map.yes)},${bindingToWire(map.no)}`;
  clearCdcForCmd();
  await writeLine(cmd);
  const ok = await readUntil((l) => l.includes("K ok") || l.includes("K err") || l.startsWith("K="));
  if (ok && ok.includes("err")) {
    log("保存失败");
    return;
  }
  log(`已保存 ${cmd}`);
}

async function resetDevice() {
  clearCdcForCmd();
  await writeLine("K!");
  const line = await readUntil((l) => l.startsWith("K=") || l.includes("K ok"));
  await loadFromDevice();
  log(line ? `已恢复默认` : "已发送恢复默认");
}

function startRecord(slot) {
  selectSlot(slot);
  recording = slot;
  peakMods = map[slot]?.modifiers || 0;
  modsDown.clear();
  render();
  log(
    `键盘录制 ${SLOT_TITLE[slot]}：可按组合；若某键被系统抢走，请改点下方芯片。Esc 取消`
  );
}

function stopRecord() {
  recording = null;
  render();
}

function commitBinding(slot, binding) {
  map[slot] = binding;
  stickyMods = binding.modifiers;
  focusSlot = slot;
  stopRecord();
  render();
  log(`${SLOT_TITLE[slot]} → ${formatBinding(binding)} · 记得「保存到设备」`);
}

function onKeyDown(e) {
  if (!recording) return;
  if (e.code === "Escape") {
    e.preventDefault();
    stopRecord();
    log("已取消录制");
    return;
  }
  e.preventDefault();
  e.stopPropagation();

  const mods = eventMods(e);
  peakMods |= mods | (map[recording]?.modifiers || 0);

  if (isModifierCode(e.code)) {
    modsDown.add(e.code);
    /* Live-merge captured mods onto the slot so partial chords still show. */
    map[recording] = {
      modifiers: peakMods,
      keycode: map[recording]?.keycode || 0,
    };
    stickyMods = peakMods;
    render();
    return;
  }

  const hid = CODE_TO_HID[e.code];
  if (hid == null) {
    log(`不支持的键：${e.code}`);
    return;
  }
  commitBinding(recording, { modifiers: peakMods, keycode: hid });
}

function onKeyUp(e) {
  if (!recording) return;
  if (!isModifierCode(e.code)) return;
  e.preventDefault();
  modsDown.delete(e.code);
  peakMods |= eventMods(e);
  if (modsDown.size === 0 && peakMods !== 0) {
    commitBinding(recording, { modifiers: peakMods, keycode: 0 });
  }
}

function buildModChips() {
  const box = $("modChips");
  box.replaceChildren();
  for (const group of MOD_GROUPS) {
    const row = document.createElement("div");
    row.className = "mod-row";
    const lab = document.createElement("span");
    lab.className = "mod-label";
    lab.textContent = group.label;
    row.appendChild(lab);
    for (const m of group.bits) {
      const btn = document.createElement("button");
      btn.type = "button";
      btn.textContent = m.label;
      btn.dataset.mod = String(m.bit);
      btn.title = `${m.label} · 点按切换，立刻写到当前键`;
      btn.addEventListener("click", () => toggleModBit(m.bit));
      row.appendChild(btn);
    }
    box.appendChild(row);
  }
  const clearRow = document.createElement("div");
  clearRow.className = "mod-row";
  const clear = document.createElement("button");
  clear.type = "button";
  clear.className = "ghost";
  clear.textContent = "清空修饰";
  clear.title = "去掉当前键上的全部修饰键，保留普通键";
  clear.addEventListener("click", () => clearModsKeepKey());
  clearRow.appendChild(clear);
  box.appendChild(clearRow);
}

function buildPresets() {
  const box = $("presets");
  box.replaceChildren();
  for (const p of PRESETS) {
    const btn = document.createElement("button");
    btn.type = "button";
    btn.textContent = p.label;
    btn.title = formatBinding(p.binding);
    btn.addEventListener("click", () => {
      const slot = focusSlot || p.slot;
      map[slot] = { ...p.binding };
      focusSlot = slot;
      stickyMods = p.binding.modifiers;
      render();
      log(`${SLOT_TITLE[slot]} ← ${p.label}（${formatBinding(p.binding)}）· 记得「保存到设备」`);
    });
    box.appendChild(btn);
  }
}

function wireUi() {
  const tip = $("bindTip");
  if (tip) {
    tip.textContent = IS_MAC
      ? "Mac：点选「右 ⌘ / 右 ⌥ / 右 Ctrl」拼组合（点一下立刻写到当前键）。系统抢走的键用点选，不要依赖「键盘录制」。可用预设「右Ctrl+右⌥」或「豆包（右Ctrl+右⌘）」。"
      : "Windows：点选「右 Ctrl / 右 Alt / 右 Win」拼组合（点一下立刻写到当前键）。右 Ctrl 被其它软件占用时网页录不到——请点芯片。可用一键预设「右Ctrl+右Alt」。";
  }

  $("btnConnect").addEventListener("click", () => connect());
  $("btnDisconnect")?.addEventListener("click", () => {
    disconnect().catch((e) => log(String(e)));
  });
  /* 设备从 USB 上消失（接收端重启 → CDC 重新枚举，或用户拔线）：这是 Chrome 能给
   * 我们的最硬的证据，比"等到写失败"早得多。升级进行中时按"设备重启"归类，
   * 否则只当普通断线（otaOnDisconnect 内部按 running 决定是否覆盖失败原因）。 */
  if ("serial" in navigator && typeof navigator.serial.addEventListener === "function") {
    navigator.serial.addEventListener("disconnect", (ev) => {
      const gone = ev && ev.target ? ev.target : null;
      if (!gone || gone !== port) return;
      otaOnDisconnect(ota.running ? OTA_ERR.REBOOT : OTA_ERR.DISCONNECTED);
      disconnect({ silent: true }).catch(() => {});
    });
  }
  $("btnPickPort")?.addEventListener("click", () => connect({ forcePick: true }));
  $("btnLoad").addEventListener("click", () => loadFromDevice().catch((e) => log(String(e))));
  $("btnSave").addEventListener("click", () => saveToDevice().catch((e) => log(String(e))));
  $("btnReset").addEventListener("click", () => resetDevice().catch((e) => log(String(e))));
  $("btnApplyKey").addEventListener("click", () => applyStickyWithKey());
  $("btnClearKey")?.addEventListener("click", () => clearKeyKeepMods());
  $("keyInput").addEventListener("keydown", (e) => {
    if (e.key === "Enter") {
      e.preventDefault();
      applyStickyWithKey();
    }
  });
  const bl = $("blRange");
  bl.addEventListener("pointerdown", () => {
    blDragging = true;
  });
  bl.addEventListener("pointerup", () => {
    blDragging = false;
  });
  bl.addEventListener("pointercancel", () => {
    blDragging = false;
  });
  bl.addEventListener("input", (e) => {
    blDragging = true;
    scheduleBacklight(e.target.value);
  });
  bl.addEventListener("change", (e) => {
    if (blTimer) {
      clearTimeout(blTimer);
      blTimer = null;
    }
    blDuty = percentToDuty(e.target.value);
    blDragging = false;
    const label = $("blValue");
    if (label) label.textContent = `${dutyToPercent(blDuty)}%`;
    const screen = $("deviceScreen");
    if (screen) screen.style.setProperty("--bl", String(Math.max(0, Math.min(1, blDuty / 255))));
    sendBacklight(blDuty).catch((err) => log(String(err)));
  });
  /* If focus leaves mid-drag (rare), stop fighting the thumb. */
  bl.addEventListener("blur", () => {
    blDragging = false;
  });
  $("idleBlank")?.addEventListener("change", (e) => {
    sendIdleBlank(!!e.target.checked).catch((err) => log(String(err)));
  });
  $("ecoRadio")?.addEventListener("change", (e) => {
    sendEcoRadio(!!e.target.checked).catch((err) => log(String(err)));
  });

  document.querySelectorAll(".keycard").forEach((card) => {
    card.addEventListener("click", () => {
      selectSlot(card.dataset.slot);
    });
  });
  document.querySelectorAll(".vk-key[data-slot]").forEach((cap) => {
    const slot = cap.dataset.slot;
    const press = () => {
      selectSlot(slot);
      uiDown[slot] = true;
      if (slot === "voice") setLcdMode("talk");
      else if (slot === "yes") setLcdMode("yes");
      else if (slot === "no") setLcdMode("no");
      render();
    };
    const release = () => {
      uiDown[slot] = false;
      if (slot === "voice" && lcdMode === "talk" && !hwDown.voice) setLcdMode("idle");
      else if (slot === "yes" && lcdMode === "yes" && !hwDown.yes) setLcdMode("idle");
      else if (slot === "no" && lcdMode === "no" && !hwDown.no) setLcdMode("idle");
      syncKeyCaps();
    };
    cap.addEventListener("pointerdown", (e) => {
      e.preventDefault();
      cap.setPointerCapture?.(e.pointerId);
      press();
      log(`按下 ${slot.toUpperCase()}`);
    });
    cap.addEventListener("pointerup", release);
    cap.addEventListener("pointercancel", release);
    cap.addEventListener("lostpointercapture", release);
  });
  document.querySelectorAll("[data-rec]").forEach((btn) => {
    btn.addEventListener("click", (e) => {
      e.stopPropagation();
      startRecord(btn.dataset.rec);
    });
  });
  document.querySelectorAll("[data-clear]").forEach((btn) => {
    btn.addEventListener("click", (e) => {
      e.stopPropagation();
      const slot = btn.dataset.clear;
      map[slot] = { modifiers: 0, keycode: 0 };
      if (focusSlot === slot) stickyMods = 0;
      render();
      log(`已清除 ${SLOT_TITLE[slot]}`);
    });
  });

  window.addEventListener("keydown", onKeyDown, true);
  window.addEventListener("keyup", onKeyUp, true);
}

buildModChips();
buildPresets();
wireUi();
otaWireUi();
render();
setConnected(false);
paintLcd();
lcdClockTimer = setInterval(() => {
  if (lcdMode === "idle" || lcdMode === "away") paintLcd();
}, 60_000);
document.addEventListener("visibilitychange", () => {
  if (document.visibilityState === "visible") paintLcd();
});

if (!window.isSecureContext || location.protocol === "file:") {
  log(secureContextHint());
}

/* ============================================================================
   功能导航（tab）
   ============================================================================
   为什么用 data-tab/data-panel 而不是改路由: 这是纯静态页，加 hash 路由会牵动
   现有的初始化流程；用属性匹配最省事，也不会破坏书签/刷新语义。
   选择记在 localStorage —— 调试时反复刷新页面不用每次重新点。 */
const TAB_KEY = "zhiyan.tab";
const tabButtons = Array.from(document.querySelectorAll(".tab"));
const tabPanels = Array.from(document.querySelectorAll(".tab-panel"));

function selectTab(name) {
  const valid = tabPanels.some((p) => p.dataset.panel === name);
  if (!valid) name = "keys";
  for (const b of tabButtons) {
    const on = b.dataset.tab === name;
    b.classList.toggle("is-active", on);
    b.setAttribute("aria-selected", on ? "true" : "false");
  }
  for (const p of tabPanels) {
    p.hidden = p.dataset.panel !== name;
  }
  try { localStorage.setItem(TAB_KEY, name); } catch (_) { /* 隐私模式 */ }
  /* 切到调试页时把视图刷到底，否则看到的还是上次的位置 */
  if (name === "debug") dbgRender(true);
}

for (const b of tabButtons) {
  b.addEventListener("click", () => selectTab(b.dataset.tab));
}

/* ============================================================================
   数据调试：把接收端发来的每个字节/每一帧原样记下来
   ============================================================================
   为什么挂在 cdcFeed 而不是单独再读一次串口: Web Serial 的 reader 只能被一个
   消费者读，再开一个会把字节流撕碎。所以走"旁路嗅探"——原始解析照旧，这里只
   在旁边记录，互不影响。

   暂停的语义: 继续收集，只是不刷新画面（冻结住好看清某一段）。
   恢复时一次性补上暂停期间的内容，不会丢。 */


function dbgStamp() {
  const d = new Date();
  const p = (n, w) => String(n).padStart(w, "0");
  return `${p(d.getHours(), 2)}:${p(d.getMinutes(), 2)}:${p(d.getSeconds(), 2)}.${p(d.getMilliseconds(), 3)}`;
}

function dbgHexDump(u8) {
  /* 允许传普通数组: 调用方可能给的是拼好的帧字节，不一定是 TypedArray */
  if (!u8 || typeof u8.length !== "number") return "";
  if (typeof u8.subarray !== "function") u8 = Uint8Array.from(u8);
  const out = [];
  for (let i = 0; i < u8.length; i += 16) {
    const slice = u8.subarray(i, i + 16);
    const hex = Array.from(slice, (b) => b.toString(16).padStart(2, "0")).join(" ");
    const asc = Array.from(slice, (b) => (b >= 0x20 && b < 0x7f ? String.fromCharCode(b) : ".")).join("");
    out.push(hex.padEnd(47, " ") + "  " + asc);
  }
  return out.join("\n");
}

function dbgPush(kind, body, bytes) {
  dbg.bytes += bytes ? bytes.length : 0;
  if (kind === "text") dbg.lines++;
  else if (kind === "frame") dbg.frames++;
  else if (kind === "error") dbg.badFrames++;

  /* 文本里的 CRLF 去掉再存，否则每条会多出一个空行 */
  const clean = kind === "text" ? String(body).replace(/\r/g, "") : body;
  dbg.entries.push({
    ts: dbgStamp(),
    kind,
    body: clean,
    hex: bytes && bytes.length ? dbgHexDump(bytes) : "",
  });
  if (dbg.entries.length > dbg.MAX) {
    const drop = dbg.entries.length - dbg.MAX;
    dbg.entries.splice(0, drop);
    /* 已经渲染的行比数组还多时，必须整块重画，否则增量索引会错位 */
    if (dbg.rendered > 0) dbg.rendered = Math.max(0, dbg.rendered - drop);
  }
  dbg.dirty = true;
}

function dbgWant(kind) {
  const sel = dbgEl("dbgFilter");
  /* 空串也当"全部": <select> 理论上总有默认值, 但异常情况下不该把所有行都过滤掉，
     那会让调试页看起来"收不到数据"，反而更难查。 */
  const f = sel && sel.value ? sel.value : "all";
  if (f === "all") return true;
  if (f === "error") return kind === "error";
  return kind === f;
}

function dbgMakeRow(e) {
  const row = document.createElement("div");
  row.className = "dbg-row";
  if (e.kind === "frame") row.classList.add("is-frame");
  if (e.kind === "error") row.classList.add("is-error");

  const ts = document.createElement("span");
  ts.className = "dbg-ts";
  ts.textContent = e.ts;

  const tag = document.createElement("span");
  const tagClass =
    e.kind === "text" ? "dbg-tag-text" :
    e.kind === "frame" ? "dbg-tag-frame" :
    e.kind === "error" ? "dbg-tag-error" : "dbg-tag-info";
  tag.className = "dbg-tag " + tagClass;
  tag.textContent =
    e.kind === "text" ? "TEXT" :
    e.kind === "frame" ? "FRAME" :
    e.kind === "error" ? "ERR" : "INFO";

  const body = document.createElement("span");
  body.className = "dbg-body";
  body.textContent = e.body;
  const hexChk = dbgEl("dbgHex");
  if (hexChk && hexChk.checked && e.hex) {
    const pre = document.createElement("span");
    pre.className = "dbg-hex";
    pre.textContent = e.hex;
    body.appendChild(pre);
  }

  row.append(ts, tag, body);
  return row;
}

/**
 * 渲染。full=true 时整块重画（过滤条件变了、或数组被裁剪过）。
 * 否则只追加"还没画过"的那部分 —— 3000 行全量重画会明显卡。
 */
function dbgRender(full) {
  const logEl = dbgEl("dbgLog");
  if (!logEl || dbg.paused) return;
  if (full) {
    logEl.textContent = "";
    dbg.rendered = 0;
  }
  const frag = document.createDocumentFragment();
  let shown = 0;
  for (let i = dbg.rendered; i < dbg.entries.length; i++) {
    const e = dbg.entries[i];
    if (!dbgWant(e.kind)) continue;
    frag.appendChild(dbgMakeRow(e));
    shown++;
  }
  /* rendered 记的是"检查到数组哪个位置"，不是"画了多少行" —— 过滤会跳过条目 */
  dbg.rendered = dbg.entries.length;
  if (shown) logEl.appendChild(frag);

  if (!logEl.childElementCount) {
    logEl.innerHTML = '<div class="dbg-empty">还没有数据。连接接收端后，它发来的每一行/每一帧都会出现在这里。</div>';
  }
  const auto = dbgEl("dbgAutoScroll");
  if (auto && auto.checked) {
    logEl.scrollTop = logEl.scrollHeight;
  }
  dbgUpdateStat();
  dbg.dirty = false;
}

function dbgUpdateStat() {
  const el = dbgEl("dbgStat");
  if (!el) return;
  if (!port) {
    el.textContent = "未连接。连接接收端后这里会实时出现数据。";
    return;
  }
  const bad = dbg.badFrames;
  el.innerHTML =
    `共 <span class="on">${dbg.bytes}</span> B · ` +
    `<span class="on">${dbg.lines}</span> 行文本 · ` +
    `<span class="on">${dbg.frames}</span> 帧 · ` +
    `<span class="${bad ? "err" : ""}">${bad}</span> 个坏帧` +
    (dbg.paused ? ' · <span class="warn">已暂停（仍在收集）</span>' : "");
}

/* 100 ms 节流：串口可能一秒几百行，逐条渲染会把主线程占死 */
setInterval(() => {
  if (dbg.dirty && !dbg.paused) dbgRender(false);
}, 100);

const dbgPauseBtn = dbgEl("dbgPause");
if (dbgPauseBtn) {
  dbgPauseBtn.addEventListener("click", () => {
    dbg.paused = !dbg.paused;
    dbgPauseBtn.textContent = dbg.paused ? "继续" : "暂停";
    dbgPauseBtn.classList.toggle("primary", dbg.paused);
    if (!dbg.paused) dbgRender(true); /* 恢复时补上暂停期间的内容 */
    dbgUpdateStat();
  });
}

document.getElementById("dbgClear")?.addEventListener("click", () => {
  dbg.entries.length = 0;
  dbg.rendered = 0;
  dbg.bytes = dbg.lines = dbg.frames = dbg.badFrames = 0;
  const logEl = dbgEl("dbgLog");
  if (logEl) logEl.textContent = "";
  dbgRender(true);
});

dbgEl("dbgFilter")?.addEventListener("change", () => dbgRender(true));
dbgEl("dbgHex")?.addEventListener("change", () => dbgRender(true));

document.getElementById("dbgExport")?.addEventListener("click", () => {
  if (!dbg.entries.length) { log("没有可导出的数据"); return; }
  const lines = dbg.entries.map((e) => {
    const head = `[${e.ts}] ${e.kind.toUpperCase().padEnd(5)} ${e.body}`;
    return e.hex ? `${head}\n    ${e.hex.split("\n").join("\n    ")}` : head;
  });
  const blob = new Blob([lines.join("\n") + "\n"], { type: "text/plain;charset=utf-8" });
  const a = document.createElement("a");
  a.href = URL.createObjectURL(blob);
  a.download = `zhiyan-serial-${new Date().toISOString().replace(/[:.]/g, "-")}.log`;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 2000);
  log(`已导出 ${dbg.entries.length} 条`);
});

/* 恢复上次选中的 tab（默认快捷键页） */
try {
  selectTab(localStorage.getItem(TAB_KEY) || "keys");
} catch (_) {
  selectTab("keys");
}

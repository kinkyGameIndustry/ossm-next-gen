import { setupUpdates } from "./updates.js";
import { startSession, decodeKey } from "./ossm-secure.js";
// ---- State ----
// Settings in slider units: depth/stroke/speed in %, sensation -100..100
const DEFAULTS = {pattern: 0, depth: 75, stroke: 50, speed: 75, sensation: 0, duration: 20};
// Live playback runs this far behind the machine, to bridge WiFi jitter. It adapts to the
// measured lateness of the samples, between these limits.
const DELAY_MIN_MS = 60, DELAY_MAX_MS = 600;
const LATE_WINDOW = 500;    // samples (5 s) for the lateness estimate
const LIVE_WINDOW_S = 10;
const $ = id => document.getElementById(id);
const S = {
  mode: "live", units: "abs", delay: 150, late: [], delayT: 0, series: {p: true, v: false, a: false},
  preview: {...DEFAULTS}, device: null, duration: DEFAULTS.duration,
  info: {minPosition: 10, maxPosition: 190, rateHz: 100, patterns: [{idx: 0, name: "Simple Stroke", description: ""}]},  live: [], offset: null, count: 0, rateT: performance.now(), connected: false,
  expected: null, recorder: null, ws: null, control: false, code: null, lastPing: 0, authRetries: 0, notice: null, lastSet: 0, playing: false, playT: 0, lastFrame: performance.now(),
};
// ---- What the OSSM last said (docs/device-link.md) ----
// machineView is pure: scripts/test-live.cjs cuts it out between these markers.
// <machine-view>
const STALE_MS = 3000;
const FAULTY = "fault", UNKNOWN = "unknown";
/**
 * The machine state and the operator, from the last messages of this connection.
 * link: {hello, machine, status, state, at: {<type>: time received}}, times like `now` in ms.
 * Unknown until the first status, and when the last one is too old.
 */
function machineView(link, now) {
  const unknown = {state: UNKNOWN, operator: "free", you: false, fault: null, moving: false};
  // A negative age: the clock was set back, so the age is not known either
  const fresh = type => { const age = now - link.at[type]; return !!link[type] && age >= 0 && age <= STALE_MS; };
  if (link.hello?.features?.includes("machine")) {
    const m = link.machine;
    if (!fresh("machine") || !["ready", "homing", "active", "paused", FAULTY].includes(m.state)) return unknown;
    const operator = ["free", "m5", "ble", "viewer", "ost", "app"].includes(m.operator) ? m.operator : "app";
    return {state: m.state, operator, you: !!m.you, fault: m.fault ?? null, moving: !!m.moving};
  }
  // Older firmware
  if (!fresh("status") || !fresh("state")) return unknown;
  const {motor, homing, fault, control} = link.status, engine = link.state.engine;
  const moving = motor === "moving" || motor === "stopping";
  return {
    state: fault || homing === "failed" ? FAULTY
      : engine === "homing" || homing === "homing" ? "homing"
      : engine === "playing" || engine === "manual" || moving ? "active"
      : engine === "paused" ? "paused" : "ready",
    operator: control === "you" ? "viewer" : control === "other" ? "app" : "free",
    you: control === "you",
    fault: fault || (homing === "failed" ? "homing_failed" : null),
    moving,
  };
}
// </machine-view>
// Date.now also counts the time a phone was asleep, performance.now may not
const view = () => machineView(S.link, Date.now());
const known = () => view().state !== UNKNOWN;
const noLink = () => ({hello: null, machine: null, status: null, state: null, at: {}});
S.link = noLink();
const canControl = () => S.control && S.connected && !ota.busy && !S.stopPending && known();
const lockedText = what => S.control && S.connected ? "Waiting for the status of the OSSM." : "Unlock controls to " + what + ".";
const isLockedText = text => /^(Unlock|Waiting for)/.test(text);
const OPERATORS = {free: "Nobody", m5: "M5 remote", ble: "Bluetooth remote", viewer: "Another viewer", ost: "OSSM Streaming Tools", app: "Another app"};
const span = () => S.info.maxPosition - S.info.minPosition;
const settings = () => S.mode === "live" && S.device ? S.device : S.preview;
try { const u = localStorage.getItem("ossm-units"); if (u === "abs" || u === "rel") S.units = u; } catch (e) {}

const root = $("device");
const css = name => getComputedStyle(root).getPropertyValue(name).trim();
const symbols={
 sun:'M12 2v2m0 16v2M2 12h2m16 0h2M5 5l1.5 1.5m11 11L19 19M5 19l1.5-1.5m11-11L19 5M17 12a5 5 0 1 1-10 0 5 5 0 1 1 10 0',
 moon:'M20 15a9 9 0 0 1-11-11A9 9 0 1 0 20 15Z',
 options:'M4 6h3m4 0h9M4 12h9m4 0h3M4 18h3m4 0h9M11 6a2 2 0 1 1-4 0 2 2 0 1 1 4 0M17 12a2 2 0 1 1-4 0 2 2 0 1 1 4 0M11 18a2 2 0 1 1-4 0 2 2 0 1 1 4 0',
 live:'M9 8a5 5 0 0 0 0 8m6-8a5 5 0 0 1 0 8M6 4a10 10 0 0 0 0 16M18 4a10 10 0 0 1 0 16M13.5 12a1.5 1.5 0 1 1-3 0 1.5 1.5 0 1 1 3 0',
 preview:'M2 12Q12 -3 22 12Q12 27 2 12ZM15 12a3 3 0 1 1-6 0 3 3 0 1 1 6 0',
 graphs:'M9 4H4v5m11-5h5v5M9 20H4v-5m11 5h5v-5',
 wave:'M2 12c4 0 3-8 7-8s2 16 6 16 4-8 7-8',
 down:'M6 9l6 6 6-6',arr:'M9 5l7 7-7 7',close:'M6 6l12 12M6 18 18 6',
 depth:'M20 4v16M3 12h13m-5-5 5 5-5 5',stroke:'M3 12h18m-5-5 5 5-5 5M8 7l-5 5 5 5',
 speed:'M3 18a10 10 0 1 1 18 0H3Zm9-5 4-5',sensation:'M3 10v4m4-8v12m5-15v18m5-15v12m4-8v4',
 pause:'M6 4h3.5v16H6zM14.5 4H18v16h-3.5z',play:'M6 4l13 8-13 8z',stop:'M5 5h14v14H5z',
 firmware:'M5 5h14v14H5zM9 9h6v6H9zM9 2v3m6-3v3M9 19v3m6-3v3M2 9h3m-3 6h3m14-6h3m-3 6h3',
 debug:'M8 8h8q2 0 2 3v4a6 6 0 0 1-12 0v-4q0-3 2-3Zm1-1V6a3 3 0 0 1 6 0v1M6 10 3 7m3 7H2m5 3-4 3m15-10 3-3m-3 7h4m-5 3 4 3m-9-6v6',
 update:'M12 3v12m-5-5 5 5 5-5M4 16v4h16v-4',
 check:'M20 10a8 8 0 1 0-1 7m1-13v6h-6'
};
const ico=name=>'<svg class="ico '+name+'" aria-hidden="true" viewBox="0 0 24 24"><path d="'+symbols[name]+'" '+(['stop','pause','play'].includes(name)?'fill="currentColor"':'')+'/></svg>';
function label(id, name, txt="") {
  const button = $(id), key = name + txt;
  if (button.dataset.label === key) return;
  button.dataset.label = key;
  button.innerHTML = ico(name)+txt;
}
label('theme','sun'); label('options','options');label('graphs','graphs');label('close','close');
label('live','live','Live');label('preview','preview','Preview');label('stop','stop','Stop');
$('pick').insertAdjacentHTML('afterbegin',ico('wave'));$('pick').insertAdjacentHTML('beforeend',ico('down'));
label('debug','debug','Debug'+ico('arr'));
label('presets','options','Presets');
const fields=[['depth','Depth'],['stroke','Stroke'],['speed','Speed'],['sensation','Sensation']];
for(const [id,title] of fields){
 $('faders').insertAdjacentHTML('beforeend','<div class="fader"><label class="row" for="'+id+'">'+ico(id)+'<span id="'+id+'Name">'+title+'</span><output id="'+id+'Val" for="'+id+'"></output></label><div class="range"><input type="range" id="'+id+'" min="'+(id==='sensation'?-100:0)+'" max="100" aria-label="'+title+'"></div></div>');
 }
function fillRange(input){
 const pct=100*(+input.value-input.min)/Math.max(1,input.max-input.min),origin=+input.min<0?50:0;
 input.style.setProperty('--from',Math.min(pct,origin)+'%');
 input.style.setProperty('--to',Math.max(pct,origin)+'%');
}

try { root.classList.toggle("light",localStorage.getItem("ossm-theme")==="light"); } catch {}
function renderTheme(){ label("theme",root.classList.contains("light")?"moon":"sun"); }
renderTheme();
$("theme").onclick=()=>{
  root.classList.toggle("light"); renderTheme();
  try { localStorage.setItem("ossm-theme",root.classList.contains("light")?"light":"dark"); } catch {}
};
const titles={presets:"Presets",name:"Name of the OSSM",safety:"Safety limits",resistance:"Torque · Advanced",tuning:"Motor tuning",access:"Pair OSSM",debug:"Debug",graphs:"Motion graph",options:"Settings",firmware:"Firmware"};
function openPanel(id) {
  $("heading").textContent=titles[id];
  for(const name of Object.keys(titles)) $(name+"Panel").hidden=id!==name;
  if(!$("sheet").open) $("sheet").showModal();
  if (id === "graphs" || id === "debug") {
    if (S.recorder) recompute();
    else loadSim();
  }
  if (id === "resistance") { $("trackingMessage").textContent=""; renderResistance(); }
  if (id === "tuning") { endTest(); wiz = null; $("tuneMessage").textContent=""; renderTuning(); }
  if (id === "safety") { safetyDraft = null; $("safetyMessage").textContent = ""; renderSafety(); }
  if (id === "name") { $("ownName").value = S.name?.own || ""; $("nameMessage").textContent = ""; renderName(); }
  if (id === "presets") { $("presetMessage").textContent = ""; renderPresets(); }
  $(id+"Panel").scrollTop=0;
  $("close").focus();
}
// Panels with their own button; the others open from Settings
for(const id of Object.keys(titles)) if($(id)) $(id).onclick=()=>openPanel(id);
for(const button of document.querySelectorAll("[data-panel]")) button.onclick=()=>openPanel(button.dataset.panel);
$("close").onclick=()=>$("sheet").close();
const ota=setupUpdates(S,send,renderControls);
// ---- Torque: when it meets resistance ----
// Profiles are presets of the viewer: picking one sends all of its values.
const PROFILES = {
  Soft: {give: 25, hold: 2000, attempts: 2, gspeed: 40, rspeed: 15, rforce: "same", after: "reverse", creep: 0, detect: 350,
    desc: "Backs off far and waits, tries again slowly, then turns around."},
  Balanced: {give: 12, hold: 1000, attempts: 3, gspeed: 60, rspeed: 25, rforce: "same", after: "shorter", creep: 0, detect: 300,
    desc: "Backs off a little, waits a second, tries three times, then shortens the stroke."},
  Firm: {give: 5, hold: 400, attempts: 4, gspeed: 80, rspeed: 40, rforce: "same", after: "shorter", creep: 2, detect: 250,
    desc: "Barely backs off and returns quickly. Creeps 2 mm deeper each stroke."},
  Persistent: {give: 8, hold: 800, attempts: 6, gspeed: 60, rspeed: 20, rforce: "same", after: "shorter", creep: 3, detect: 300,
    desc: "Keeps trying, then shortens the stroke and creeps 3 mm deeper each stroke."},
};
const PROFILE_KEYS = ["give", "hold", "attempts", "gspeed", "rspeed", "rforce", "after", "creep", "detect"];
const RES_SLIDERS = {
  give: {name: "Give way", min: 0, max: 40, value: v => v ? v + " mm" : "stay where pushed", box: "resFaders"},
  hold: {name: "Hold", min: 0, max: 5000, step: 100, value: v => (v / 1000).toFixed(1) + " s", box: "resFaders"},
  attempts: {name: "Attempts", min: 1, max: 6, value: v => v >= 6 ? "keep trying" : String(v), box: "resFaders"},
  gspeed: {name: "Give-way speed", min: 10, max: 120, value: v => v + " mm/s", box: "advGive"},
  rspeed: {name: "Retry speed", min: 5, max: 60, value: v => v + " mm/s", box: "advRetry"},
  creep: {name: "Creep per stroke", hint: "with Shorter stroke", min: 0, max: 10, value: v => v ? v + " mm" : "off", box: "advAfter"},
  detect: {name: "React after", min: 100, max: 1000, step: 50, value: v => v + " ms", box: "advDetect"},
  output: {name: "Force", min: 1, max: 100, value: v => v + "%", box: "resFaders"},
  accel: {name: "Recovery acceleration", min: 50, max: 300, step: 10, value: v => v + " mm/s²", box: "advMotor"},
  error: {name: "Position error", hint: "beyond normal trailing", min: 2, max: 10, value: v => v + " mm", box: "advMotor"},
};
for (const [k, d] of Object.entries(RES_SLIDERS))
  $(d.box).insertAdjacentHTML("beforeend", '<div class="fader"><label class="row" for="r_' + k + '"><span>' + d.name +
    (d.hint ? ' <span class="hint">· ' + d.hint + '</span>' : '') + '</span><output id="r_' + k + 'Val" for="r_' + k + '"></output></label>' +
    '<div class="range"><input type="range" id="r_' + k + '" min="' + d.min + '" max="' + d.max + '" step="' + (d.step || 1) + '" aria-label="' + d.name + '"></div></div>');
for (const name of [...Object.keys(PROFILES), "Custom"])
  $("profiles").insertAdjacentHTML("beforeend", '<button data-v="' + name + '" aria-pressed="false">' + name + '</button>');
const profileOf = t => Object.keys(PROFILES).find(n => PROFILE_KEYS.every(k => PROFILES[n][k] === t[k])) || "Custom";
// Values just set here, shown until the machine confirms them
const trackingEdit = {values: {}, at: 0, timer: null, pending: {}};
const resAllowed = () => S.mode === "live" && canControl() && !!S.tracking;
function setTracking(values) {
  if (!resAllowed()) return;
  Object.assign(trackingEdit.values, values);
  Object.assign(trackingEdit.pending, values);
  Object.assign(S.tracking, values);
  trackingEdit.at = Date.now();
  // At most 10 updates per second, like the sliders
  if (!trackingEdit.timer) trackingEdit.timer = setTimeout(() => {
    if (resAllowed()) send({type: "tracking", ...trackingEdit.pending});
    trackingEdit.pending = {};
    trackingEdit.timer = null;
  }, 100);
  renderResistance();
}
function trackingState(m) {
  if (!m) return null;
  if (Date.now() - trackingEdit.at < 600) return {...m, ...trackingEdit.values};
  trackingEdit.values = {};
  return m;
}
for (const k of Object.keys(RES_SLIDERS)) $("r_" + k).oninput = e => setTracking({[k]: +e.target.value});
$("profiles").onclick = e => {
  const name = e.target.closest("button")?.dataset.v;
  if (!PROFILES[name]) return;
  const {desc, ...values} = PROFILES[name];
  setTracking(values);
};
for (const id of ["rforce", "after"]) $(id).onclick = e => {
  const v = e.target.closest("button")?.dataset.v;
  if (v) setTracking({[id]: v});
};
// Open unless chosen otherwise, as long as Start and Stop stay in view
let resChoice = null, resFits = null;
try { resChoice = localStorage.getItem("ossm-resistance"); } catch {}
$("resHead").insertAdjacentHTML("beforeend", ico("down"));
$("resHead").onclick = () => {
  resChoice = $("res").classList.contains("closed") ? "open" : "closed";
  try { localStorage.setItem("ossm-resistance", resChoice); } catch {}
  renderResistance();
};
$("advDone").onclick = () => $("sheet").close();
// Torque is a switch for every pattern (firmware 2.4): `on` in the tracking state
const torqueOn = () => S.mode === "live" && !!S.tracking?.on;
$("torqueSeg").onclick = e => {
  const on = e.target.closest("button")?.dataset.v === "on";
  if (!e.target.closest("button") || !resAllowed() || on === !!S.tracking.on) return;
  S.tracking.on = on;
  trackingEdit.values.on = on;
  trackingEdit.at = Date.now();
  send({type: "torque", on});
  renderResistance(); renderControls(); recompute();
};
function renderResistance() {
  const t = S.tracking, supported = t?.give != null && t?.on != null;
  const show = S.mode === "live" && supported;
  $("res").hidden = !show;
  if (supported) {
    $("res").classList.toggle("off", !t.on);
    for (const b of $("torqueSeg").children) { b.setAttribute("aria-pressed", (b.dataset.v === "on") === !!t.on); b.disabled = !resAllowed(); }
  }
  $("screen").classList.toggle("has-res", show);
  $("resistanceOption").hidden = !supported;
  if (!supported) return;
  const open = resChoice ? resChoice === "open" : resFits !== false;
  $("res").classList.toggle("closed", !open);
  $("resHead").setAttribute("aria-expanded", open);
  // Whether the open card fits, once it shows (Torque on)
  if (show && t.on && !resChoice && resFits === null) requestAnimationFrame(() => {
    if (resFits !== null || $("res").hidden) return;
    const screen = $("screen");
    resFits = screen.scrollHeight <= screen.clientHeight + 1;
    if (!resFits) renderResistance();
  });
  const profile = profileOf(t), allowed = resAllowed();
  $("resSummary").textContent = profile;
  $("profileDesc").textContent = PROFILES[profile]?.desc || "Your own settings.";
  for (const b of $("profiles").children) { b.setAttribute("aria-pressed", b.dataset.v === profile); b.disabled = !allowed; }
  for (const id of ["rforce", "after"]) for (const b of $(id).children) { b.setAttribute("aria-pressed", b.dataset.v === t[id]); b.disabled = !allowed; }
  for (const [k, d] of Object.entries(RES_SLIDERS)) {
    const input = $("r_" + k);
    if (t[k] == null) continue;
    if (document.activeElement !== input || !allowed) input.value = t[k];
    input.disabled = !allowed;
    fillRange(input);
    $("r_" + k + "Val").value = d.value(t[k]);
  }
  if (!allowed) $("trackingMessage").textContent = lockedText("make changes");
  else if (isLockedText($("trackingMessage").textContent)) $("trackingMessage").textContent = "";
}
// ---- Motor tuning, see tuning.rs ----
// S.tuning stays null with firmware that does not send it.
S.tuning = null;
// The baseline, as Settings::DEFAULT in tuning.rs
const TUNE_NORMAL = {rate: 200, soft: 0, accel: 50000, ff: -1, speedP: 60, speedI: 100, positionP: 25};
const gainText = i => v => v + "%" + (S.tuning?.own ? " · " + (v === 100 ? S.tuning.own[i] : Math.round(S.tuning.own[i] * v / 100)) : "");
const TUNE_SLIDERS = {
  soft: {name: "Softer turns", min: 0, max: 100, step: 5, value: v => v ? v + "%" : "off", box: "tuneTurns"},
  accel: {name: "Motor acceleration", min: 15000, max: 50000, step: 1000, value: v => (v / 1000) + "k rpm/s", box: "tuneFollowFaders"},
  ff: {name: "Feedforward", min: 0, max: 98, value: v => v + "%", box: "tuneFollowFaders"},
  positionP: {name: "Position gain", min: 25, max: 200, step: 5, value: gainText(2), box: "tuneBox_positionP"},
  speedP: {name: "Speed gain", min: 25, max: 200, step: 5, value: gainText(0), box: "tuneBox_speedP"},
  speedI: {name: "Integration time", hint: "higher is softer", min: 50, max: 400, step: 10, value: gainText(1), box: "tuneBox_speedI"},
};
for (const [k, d] of Object.entries(TUNE_SLIDERS))
  $(d.box).insertAdjacentHTML("beforeend", '<div class="fader" id="t_' + k + 'Row"><label class="row" for="t_' + k + '"><span>' + d.name +
    (d.hint ? ' <span class="hint">· ' + d.hint + '</span>' : '') + '</span><output id="t_' + k + 'Val" for="t_' + k + '"></output></label>' +
    '<div class="range"><input type="range" id="t_' + k + '" min="' + d.min + '" max="' + d.max + '" step="' + (d.step || 1) + '" aria-label="' + d.name + '"></div></div>');
// Values just set here, shown until the machine confirms them
const tuneEdit = {values: {}, at: 0, timer: null, pending: {}};
const tuneAllowed = () => canControl() && !!S.tuning;
function setTuning(values) {
  if (!tuneAllowed()) return;
  if (Object.entries(values).some(([k, v]) => S.tuning[k] !== v)) wizLag = newLag(lagOf(wizLag) ?? wizLag.before);
  for (const target of [tuneEdit.values, tuneEdit.pending, S.tuning]) Object.assign(target, values);
  tuneEdit.at = Date.now();
  $("tuneMessage").textContent = "";
  if (!tuneEdit.timer) tuneEdit.timer = setTimeout(() => {
    if (tuneAllowed()) send({type: "tuning", ...tuneEdit.pending});
    tuneEdit.pending = {};
    tuneEdit.timer = null;
  }, 100);
  renderTuning();
}
function tuningState(m) {
  if (Date.now() - tuneEdit.at < 600) return {...m, ...tuneEdit.values};
  tuneEdit.values = {};
  return m;
}
// A change made by hand ends comparing with the values before it
const tune = values => { if (wiz) wiz.other = null; setTuning(values); };
for (const k of Object.keys(TUNE_SLIDERS)) $("t_" + k).oninput = e => tune({[k]: +e.target.value});
$("tuneRate").onclick = e => { const v = e.target.closest("button")?.dataset.v; if (v) tune({rate: +v}); };
// Starts low: at 100 positions per second a lot of feedforward can be louder
$("tuneFollow").onclick = e => {
  const v = e.target.closest("button")?.dataset.v;
  if (v && (v === "ff") !== (S.tuning?.ff >= 0)) tune({ff: v === "ff" ? 30 : -1});
};
$("tuneReset").onclick = () => setTuning(TUNE_NORMAL);
$("tuneSave").onclick = () => saveTuning();
// Together with the values shown, also when the last change was not sent yet
function saveTuning(values = {}) {
  if (!tuneAllowed()) return;
  // Stands still, so it can be written right away
  endTest();
  const t = S.tuning;
  for (const k of Object.keys(TUNE_NORMAL)) if (!(k in values)) values[k] = t[k];
  setTuning(values);
  clearTimeout(tuneEdit.timer); tuneEdit.timer = null; tuneEdit.pending = {};
  $("tuneMessage").textContent = "Saving…";
  send({type: "tuning", ...values, save: true});
}
function tuningReply(m) {
  if (m.saved) {
    if (wiz && $("sheet").open && !$("tuningPanel").hidden) openPanel("tuning");
    // Written to its memory only while the rod stands still
    $("tuneMessage").textContent = view().state !== "ready"
      ? "The OSSM saves this as soon as the machine stops. Do not cut the power before that."
      : "Saved. The OSSM keeps this after a restart and an update.";
  } else if (!m.ok) $("tuneMessage").textContent = m.reason === "store_failed" ? "Could not be saved. It applies until a restart." : "Not applied.";
}

// The guide: one setting per step, from the least effect on the movement to
// the most. It uses the controls of the panel itself.
const TUNE_STEPS = [
  {tune: "rate", keys: ["rate"], has: t => t.rates.length, effect: "Does not change the movement, only makes it finer",
    text: "How often the motor gets a new position. More often means smaller steps, so it runs smoother and usually quieter."},
  {tune: "follow", keys: ["accel", "ff"], has: t => t.own, effect: "Rounds off the steps, hardly noticeable down to 45k",
    text: "How the motor goes from one position to the next. A little lower takes the edge off. Much lower makes fast strokes and stopping gentler too."},
  {tune: "speedP", keys: ["speedP"], has: t => t.own, effect: "Little effect on the movement, a lot on the sound",
    text: "How hard the motor corrects its speed. Lower often takes away ticking and hiss."},
  {tune: "speedI", keys: ["speedI"], has: t => t.own, effect: "Some effect: gives a little more under load",
    text: "How quickly the motor builds up force when it falls behind. Higher is softer. 100% is fine for most machines."},
  {tune: "positionP", keys: ["positionP"], has: t => t.own, effect: "Clear effect: the rod trails further behind",
    text: "How tightly the rod follows. Lower is softer and quieter. If Torque sees resistance that is not there, or the rod feels loose, raise it."},
  {tune: "soft", keys: ["soft"], has: () => true, effect: "The most effect: changes how strokes feel",
    text: "Turns around more gradually at both ends. Short fast strokes then no longer reach their full speed."},
];
// step: -1 is the introduction, the number of steps is the summary.
// before: the values when this step was opened. other: what Compare switches to.
let wiz = null;
const standard = step => Object.fromEntries(step.keys.map(k => [k, TUNE_NORMAL[k]]));
const wizSteps = () => TUNE_STEPS.filter(s => S.tuning && s.has(S.tuning));
const picked = keys => Object.fromEntries(keys.map(k => [k, S.tuning[k]]));
function wizGo(step) {
  wiz = {step, before: S.tuning ? picked(Object.keys(TUNE_NORMAL)) : {}, other: null};
  $("tuneMessage").textContent = "";
  $("tuningPanel").scrollTop = 0;
  renderTuning();
}
function startGuide() { openPanel("tuning"); wizGo(-1); }
// Once per visit, on a machine that was never tuned
let wizOffered = false;
function offerGuide() {
  if (wizOffered || S.tuning?.stored !== "none" || !tuneAllowed() || S.mode !== "live" || document.querySelector("dialog[open]")
    || view().state !== "ready") return;
  wizOffered = true;
  startGuide();
}
$("wizStart").onclick = startGuide;
$("wizNext").onclick = () => { if (wiz.step >= wizSteps().length) saveTuning(); else wizGo(wiz.step + 1); };
$("wizBack").onclick = () => { if (wiz.step < 0) $("sheet").close(); else wizGo(wiz.step - 1); };
$("wizKeep").onclick = () => saveTuning({...TUNE_NORMAL});
$("wizSuggest").onclick = () => tune(standard(wizSteps()[wiz.step]));
$("wizCompare").onclick = () => {
  const keys = wizSteps()[wiz.step].keys, now = picked(keys);
  const back = wiz.other;
  setTuning(back || Object.fromEntries(keys.map(k => [k, wiz.before[k]])));
  wiz.other = back ? null : now;
  renderTuning();
};
// Test strokes: after a restart depth, stroke and speed are 0, so the guide
// brings its own. What was set before comes back when the guide ends.
const TEST_STROKES = {depth: 60, stroke: 40, speed: 25, sensation: 0};
let wizTest = null;
const testRuns = () => !!wizTest && ["active", "homing"].includes(view().state);
const testPattern = () => (S.info.patterns.find(p => p.name === "Simple Stroke") || S.info.patterns[0])?.idx;
function setMotion(values) {
  const set = {};
  for (const [k, v] of Object.entries(values)) { S.device[k] = Math.min(v, cap(k)); set[k] = S.device[k] / 100; delete pendingSet[k]; }
  S.lastSet = Date.now();
  send({type: "set", ...set});
}
$("wizToggle").onclick = () => {
  if (!tuneAllowed() || !S.device || S.mode !== "live") return;
  if (testRuns()) return send({type: "pause"});
  if (!wizTest) {
    wizTest = {};
    for (const k of SLIDERS) wizTest[k] = S.device[k];
    setMotion(TEST_STROKES);
  }
  S.selected = null;
  send({type: "play", pattern: testPattern()});
  wizLag = newLag();
  renderControls();
};
function endTest() {
  if (!wizTest) return;
  const before = wizTest, runs = testRuns();
  wizTest = null;
  if (!S.control || !S.connected || !S.device) return;
  if (runs) send({type: "pause"});
  setMotion(before);
  renderControls();
}
$("sheet").addEventListener("close", () => { endTest(); wiz = null; });
for (const [id, k] of [["wizSpeed", "speed"], ["wizStroke", "stroke"]])
  $(id).oninput = e => { $(k).value = e.target.value; $(k).dispatchEvent(new Event("input")); };
// How far the rod trails what is asked, on average: with Torque on the
// machine measures it. Starts over with every change, once that has settled.
const newLag = before => ({sum: 0, n: 0, from: performance.now() + 2000, before});
let wizLag = newLag();
const lagOf = lag => lag.n >= 200 ? lag.sum / lag.n : null;
function countLag(m) {
  if (!wiz || !testRuns() || m.errorMm == null || m.recovering || m.phase !== "moving" || performance.now() < wizLag.from) return;
  wizLag.sum += Math.abs(m.errorMm); wizLag.n++;
  if (wizLag.n % 100 === 0) renderTuning();
}
// Whether the motor already has the value: changes to it wait for a turn
function tuneArrived(step, t) {
  if (step.tune === "follow") return t.ramp === (t.ff >= 0 ? 60000 + t.ff : t.accel);
  const i = ["speedP", "speedI", "positionP"].indexOf(step.tune);
  return i < 0 || !t.now || t[step.tune] === 100 && t.now[i] === t.own[i] || Math.abs(t.now[i] - t.own[i] * t[step.tune] / 100) < 2;
}
function liveText(step, t) {
  if (!known()) return "The status of the OSSM is unknown.";
  if (S.device?.engine === "homing") return "Finding the end stops first…";
  if (!testRuns()) return "Nothing moves yet. Start moves the rod back and forth over about " + Math.round(span() * (wizTest ? S.device.stroke : TEST_STROKES.stroke) / 100) + " mm. Keep the rod free.";
  if (S.device.speed < 1 || S.device.stroke < 1) return "Speed or stroke is 0: raise it below to see it move.";
  if (step && !tuneArrived(step, t)) return "The motor takes this change over at a turn…";
  const lag = lagOf(wizLag);
  return "Running with these settings: listen and feel." + (lag == null ? "" : " The rod trails by " + lag.toFixed(1) + " mm"
    + (wizLag.before == null ? "." : ", before this change " + wizLag.before.toFixed(1) + " mm."));
}
function renderGuide(t, allowed) {
  const steps = wizSteps(), step = wiz ? steps[wiz.step] : null, end = wiz && wiz.step >= steps.length;
  $("heading").textContent = wiz ? "Motor guide" : titles.tuning;
  for (const id of ["wizHead", "wizNav"]) $(id).hidden = !wiz;
  for (const id of ["tuneIntro", "wizStart", "tuneSave", "tuneReset"]) $(id).hidden = !!wiz;
  for (const box of document.querySelectorAll("[data-tune]")) {
    const s = TUNE_STEPS.find(s => s.tune === box.dataset.tune);
    box.hidden = wiz ? step !== s : !s.has(t);
  }
  $("tuneGainTitle").hidden = !!wiz || !t.own;
  $("tuneGainHint").hidden = !t.own || (wiz ? !["speedP", "speedI", "positionP"].includes(step?.tune) : false);
  $("tuneFollowHint").hidden = !!wiz && t.ff < 0;
  $("wizTry").hidden = !step; $("wizSummary").hidden = !end; $("wizKeep").hidden = wiz?.step !== -1;
  $("wizDrive").hidden = $("wizMove").hidden = !step && !end;
  const stored = t.stored === "same";
  $("tuneSave").disabled = !allowed || stored;
  $("tuneSave").textContent = stored ? "Saved" : "Save on the OSSM";
  $("wizStart").disabled = !allowed;
  if (!wiz) return;
  $("wizNext").disabled = $("wizKeep").disabled = !allowed;
  $("wizStep").textContent = step ? "Step " + (wiz.step + 1) + " of " + steps.length : end ? "Done" : "Make your OSSM run smoother and quieter";
  $("wizImpact").textContent = step ? step.effect : "";
  $("wizImpact").hidden = !step;
  $("wizText").textContent = step ? step.text : end
    ? "These are your settings. Save them to keep them after a restart or an update. You can run this guide again from Settings."
    : steps.length + " short steps, from the least effect on the movement to the most. The guide moves the rod with slow test strokes, once you press “Start test strokes”. Keep the rod free and nobody on the machine, then listen and feel what each change does.";
  $("wizBack").textContent = wiz.step < 0 ? "Later" : "Back";
  $("wizNext").textContent = wiz.step < 0 ? "Begin" : end ? "Save on the OSSM" : "Next";
  if (step) {
    const same = keys => keys.every(k => wiz.before[k] === t[k]);
    const suggest = Object.entries(standard(step));
    $("wizSuggest").textContent = "Standard: " + (step.tune === "rate" ? TUNE_NORMAL.rate : step.tune === "follow" ? TUNE_NORMAL.accel / 1000 + "k" : TUNE_NORMAL[step.tune] ? TUNE_NORMAL[step.tune] + "%" : "off");
    $("wizSuggest").disabled = !allowed || suggest.every(([k, v]) => t[k] === v);
    $("wizCompare").textContent = wiz.other ? "Back to the new value" : "Compare with before";
    $("wizCompare").setAttribute("aria-pressed", !!wiz.other);
    $("wizCompare").disabled = !allowed || (!wiz.other && same(step.keys));
  }
  if (end) {
    const text = s => s.tune === "rate" ? t.rate : s.tune === "follow" && t.ff >= 0 ? "feedforward " + t.ff + "%" : TUNE_SLIDERS[s.keys[0]].value(t[s.keys[0]]);
    const name = s => s.tune === "rate" ? "Positions per second" : s.tune === "follow" ? "Motor follows" : TUNE_SLIDERS[s.keys[0]].name;
    $("wizSummary").innerHTML = steps.map(s => '<div class="row"><span>' + name(s) + '</span><output>' + text(s) + '</output></div>').join("");
  }
  for (const [id, k] of [["wizSpeed", "speed"], ["wizStroke", "stroke"]]) {
    const own = $(id), main = $(k);
    own.max = main.max; own.disabled = main.disabled || !wizTest;
    if (document.activeElement !== own || own.disabled) own.value = wizTest ? main.value : TEST_STROKES[k];
    fillRange(own);
    $(id + "Val").value = wizTest ? $(k + "Val").value : TEST_STROKES[k] + "%";
  }
  label("wizToggle", testRuns() ? "pause" : "play", testRuns() ? "Pause" : wizTest ? "Go on" : "Start test strokes");
  $("wizToggle").className = testRuns() ? "secondary" : "primary";
  $("wizToggle").disabled = !allowed || S.mode !== "live" || !S.device || !canStart(view());
  $("wizLive").textContent = liveText(step, t);
}
function renderTuning() {
  const t = S.tuning;
  $("tuningOption").hidden = !t;
  if (!t || $("tuningPanel").hidden) return;
  if (wiz && wiz.step > wizSteps().length) wiz.step = wizSteps().length;
  const allowed = tuneAllowed(), ff = t.ff >= 0;
  if ($("tuneRate").children.length !== t.rates.length)
    $("tuneRate").innerHTML = t.rates.map(r => '<button data-v="' + r + '">' + r + '</button>').join("");
  for (const b of $("tuneRate").children) { b.setAttribute("aria-pressed", +b.dataset.v === t.rate); b.disabled = !allowed; }
  $("tuneRateNow").textContent = !t.rates.length ? "This board has a fixed rate."
    : t.tooFast ? t.rate + " is too fast for this machine: running at " + t.rateNow + "."
    : t.rateNow === t.rate ? "Running at " + t.rateNow + "."
    : torqueOn() ? "Running at " + t.rateNow + ": Torque also reads the motor's position, which leaves no time for more."
    : "Running at " + t.rateNow + ". The higher rate starts with the next move.";
  for (const b of $("tuneFollow").children) { b.setAttribute("aria-pressed", (b.dataset.v === "ff") === ff); b.disabled = !allowed; }
  $("t_accelRow").hidden = ff; $("t_ffRow").hidden = !ff;
  $("tuneFollowHint").textContent = ff
    ? "The motor follows every position directly. More feedforward means less lag. Start low, and use 200 positions per second."
    : "Lower rounds off the steps between positions. Below 45k, fast strokes and stopping also get gentler.";
  for (const [k, d] of Object.entries(TUNE_SLIDERS)) {
    const input = $("t_" + k), value = Math.max(d.min, t[k]);
    if (document.activeElement !== input || !allowed || +input.value !== value) input.value = value;
    input.disabled = !allowed;
    fillRange(input);
    $("t_" + k + "Val").value = d.value(value);
  }
  $("tuneReset").disabled = !allowed || Object.entries(TUNE_NORMAL).every(([k, v]) => t[k] === v);
  renderGuide(t, allowed);
  if (t.failed) $("tuneMessage").textContent = "The motor did not accept a change. Stop and start again to retry.";
  else if (!allowed) $("tuneMessage").textContent = lockedText("make changes");
  else if (isLockedText($("tuneMessage").textContent) || $("tuneMessage").textContent.startsWith("The motor did")) $("tuneMessage").textContent = "";
}

// ---- Safety limits: the most the machine may do, set per machine ----
// In percent of the machine's maxima. S.limits stays null with firmware
// that does not send them.
const LIMITS = {
  speed: {name: "Max speed", min: 5, value: v => S.units === "abs" ? Math.round(v * S.info.maxVelocity / 100) + " mm/s" : v + "%"},
  depth: {name: "Max depth", min: 10, value: v => S.units === "abs" && span()>0 ? Math.round(v * span() / 100) + " mm · " + v + "%" : v + "%"},
  stroke: {name: "Max stroke", min: 5, value: v => S.units === "abs" && span()>0 ? Math.round(v * span() / 100) + " mm · " + v + "%" : v + "%"},
  acceleration: {name: "Max acceleration", min: 5, value: v => v + "%"},
};
for (const [k, d] of Object.entries(LIMITS))
  $("safetyFaders").insertAdjacentHTML("beforeend", '<div class="fader"><label class="row" for="l_' + k + '"><span>' + d.name +
    '</span><output id="l_' + k + 'Val" for="l_' + k + '"></output></label>' +
    '<div class="range"><input type="range" id="l_' + k + '" min="' + d.min + '" max="100" aria-label="' + d.name + '"></div></div>');
// Edited here, until saved
let safetyDraft = null;
// The limit on a main slider: only in Live, where the machine applies it
const cap = k => S.mode === "live" && S.limits ? S.limits[k] : 100;
const safetyAllowed = () => canControl() && !!S.limits;
function renderSafety() {
  $("safetyOption").hidden = !S.limits;
  if (!S.limits) return;
  const values = safetyDraft || S.limits, allowed = safetyAllowed();
  for (const [k, d] of Object.entries(LIMITS)) {
    const input = $("l_" + k);
    if (document.activeElement !== input || !allowed) input.value = values[k];
    input.disabled = !allowed;
    fillRange(input);
    $("l_" + k + "Val").value = d.value(values[k]);
  }
  const changed = !!safetyDraft && Object.keys(LIMITS).some(k => safetyDraft[k] !== S.limits[k]);
  $("safetySave").disabled = !allowed || !changed;
  if (!allowed) $("safetyMessage").textContent = lockedText("change the limits");
  else if (isLockedText($("safetyMessage").textContent)) $("safetyMessage").textContent = "";
}
for (const k of Object.keys(LIMITS)) $("l_" + k).oninput = e => {
  if (!safetyAllowed()) return;
  safetyDraft = {...(safetyDraft || S.limits), [k]: +e.target.value};
  $("safetyMessage").textContent = "";
  renderSafety();
};
$("safetySave").onclick = () => {
  if (!safetyAllowed() || !safetyDraft) return;
  const fraction = k => Math.round(safetyDraft[k]) / 100;
  send({type: "limits", speed: fraction("speed"), depth: fraction("depth"), stroke: fraction("stroke"), acceleration: fraction("acceleration")});
  $("safetySave").disabled = true;
  $("safetyMessage").textContent = "Saving…";
};
function limitsReply(m) {
  if (m.ok) {
    safetyDraft = null;
    $("safetyMessage").textContent = "Saved.";
  } else {
    $("safetyMessage").textContent = {moving: "Stop the machine to raise a limit.", invalid: "A limit is too low.",
      store_failed: "Applied, but could not be stored. It resets after a restart."}[m.reason] || "Not applied.";
    if (m.reason === "store_failed") safetyDraft = null;
  }
  renderSafety();
}

// ---- The machine's name ----
// {own: "" when it has none of its own, usual: the one it has by itself}
S.name = null;
function setName(name, own) {
  const id = S.info.device?.id || "", usual = "OSSM " + id.slice(-4).toUpperCase();
  S.name = id ? {own: own ? name : "", usual} : null;
  $("deviceName").textContent = name || "OSSM";
  $("nameOption").hidden = !S.info.features?.includes("name");
  renderName();
}
// As the OSSM checks it: what an M5 remote can show
const goodName = text => /^[ -~]{0,20}$/.test(text) && !/["\\]/.test(text);
function renderName() {
  if (!S.name) return;
  const allowed = canControl(), text = $("ownName").value.trim();
  $("ownName").disabled = !allowed;
  $("ownName").placeholder = S.name.usual;
  $("nameHint").textContent = goodName(text) ? "Up to 20 letters, digits and signs. Empty: " + S.name.usual + "."
    : "Only letters without accents, digits and simple signs. No quotes.";
  $("nameSave").disabled = !allowed || !goodName(text) || text === S.name.own;
  if (!allowed) $("nameMessage").textContent = lockedText("change the name");
  else if (isLockedText($("nameMessage").textContent)) $("nameMessage").textContent = "";
}
$("ownName").oninput = () => { $("nameMessage").textContent = ""; renderName(); };
$("namePanel").onsubmit = e => {
  e.preventDefault();
  if ($("nameSave").disabled) return;
  send({type: "name", name: $("ownName").value.trim()});
  $("nameSave").disabled = true;
  $("nameMessage").textContent = "Saving…";
};

// ---- A slider that is held by a limit ----
// The first try to go above it says which limit that is, the next one within
// LIMIT_TRIES_MS asks whether to raise it. No confirm(): that would also stop
// the heartbeat, and STOP has to keep working.
const LIMIT_TRIES_MS = 10000;
let limitAsk = null, limitTry = {k: "", at: -LIMIT_TRIES_MS}, limitTimer = 0;
// Not from under a running machine: the OSSM refuses that too
const runs = () => ["playing", "manual", "homing"].includes(S.device?.engine);
function heldBy(k) {
  if (k === "speed" && speedLimit() < cap(k) && !(S.device?.engine === "manual" && S.selected == null)) return {k, force: true, at: speedLimit()};
  return cap(k) < 100 ? {k, at: cap(k), to: cap(k) > 90 ? 100 : cap(k) + 10} : null;
}
function limitReached(k) {
  const held = S.mode === "live" && canControl() && heldBy(k);
  if (!held) return;
  const again = limitTry.k === k && performance.now() - limitTry.at < LIMIT_TRIES_MS;
  limitTry = {k, at: performance.now()};
  limitAsk = {...held, ask: again};
  renderLimitAsk();
}
function closeLimitAsk() { limitAsk = null; renderLimitAsk(); }
function renderLimitAsk() {
  const a = limitAsk, box = $("limitAsk");
  clearTimeout(limitTimer);
  box.hidden = !a;
  if (!a) return;
  const name = {speed: "Speed", depth: "Depth", stroke: "Stroke"}[a.k];
  $("limitTitle").textContent = name + " limit: " + a.at + "%";
  $("limitText").textContent = a.said || (a.force
    ? "With Torque on, Force " + (S.tracking.output ?? 100) + "% allows at most " + a.at + "% of the speed. More Force also pushes harder."
    : "Set in the OSSM, for every app and remote." + (!a.ask ? "" : runs() ? " Stop the machine first to raise it." : " Keep this limit, or raise it to " + a.to + "%?"));
  $("limitKeys").hidden = !a.ask;
  $("limitRaise").hidden = !!a.force || !!a.said;
  $("limitRaise").disabled = runs() || !!a.busy;
  $("limitRaise").textContent = "Raise to " + a.to + "%";
  $("limitKeep").textContent = a.force || a.said ? "OK" : "Keep " + a.at + "%";
  if (!a.ask) limitTimer = setTimeout(closeLimitAsk, 5000);
}
$("limitKeep").onclick = () => { limitTry.at = -LIMIT_TRIES_MS; closeLimitAsk(); };
$("limitRaise").onclick = () => {
  if (!canControl() || !limitAsk?.to || runs()) return;
  limitAsk.busy = true;
  send({type: "limits", [limitAsk.k]: limitAsk.to / 100});
  renderLimitAsk();
};
// The answer to that, else false
function limitRaised(m) {
  if (!limitAsk?.busy) return false;
  if (m.ok) closeLimitAsk();
  else {
    limitAsk = {...limitAsk, busy: false, said: {moving: "Not raised: the machine still moves.",
      store_failed: "Raised, but only until the OSSM restarts."}[m.reason] || "The OSSM did not raise it."};
    renderLimitAsk();
  }
  return true;
}
// A try: letting go of the slider past its end or where it was at the end
// already, or a key that wants higher
function watchLimit(k) {
  const input = $(k), atEnd = () => +input.value >= +input.max;
  let was = false, past = false;
  input.addEventListener("pointerdown", () => { was = atEnd(); past = false; });
  input.addEventListener("pointermove", e => { if (e.buttons && e.clientX > input.getBoundingClientRect().right) past = true; });
  input.addEventListener("pointerup", () => { if (atEnd() && (was || past)) limitReached(k); });
  input.addEventListener("keydown", e => {
    if (!e.repeat && atEnd() && ["ArrowRight", "ArrowUp", "PageUp", "End"].includes(e.key)) limitReached(k);
  });
}

// ---- Presets: six slots on the machine, see presets.rs ----
// null: empty; undefined: not received (older firmware)
S.presets = [];
const presetsAllowed = canControl;
function presetSummary(p) {
  const pct = x => Math.round(x * 100) + "%";
  const name = (S.info.patterns.find(q => q.idx === p.pattern)?.name || "Pattern " + p.pattern) + (p.torque ? " · Torque" : "");
  return [name, "Speed " + pct(p.speed) + " · Depth " + pct(p.depth) + " · Stroke " + pct(p.stroke)];
}
function renderPresets() {
  const supported = S.presets.some(p => p !== undefined);
  $("presets").hidden = $("presetsOption").hidden = !supported;
  if (!supported || !$("sheet").open || $("presetsPanel").hidden) return;
  const allowed = presetsAllowed();
  const rows = S.presets.map((p, slot) => {
    const row = document.createElement("div");
    row.className = "preset";
    const text = document.createElement("div"), title = document.createElement("b"), small = document.createElement("small");
    if (p) [title.textContent, small.textContent] = presetSummary(p).map((t, i) => i ? t : (slot + 1) + " · " + t);
    else { title.textContent = (slot + 1) + " · Empty"; small.textContent = "Save what runs now"; }
    text.append(title, small);
    const button = (cls, label, action) => {
      const b = document.createElement("button");
      b.className = cls; b.textContent = label; b.disabled = !allowed; b.onclick = action;
      b.setAttribute("aria-label", label + " preset " + (slot + 1));
      return b;
    };
    row.append(text);
    if (p) row.append(button("load", "Load", () => loadPreset(p)));
    row.append(button("secondary", "Save", () => savePreset(slot)));
    if (p) row.append(button("clear link", "Clear", () => {
      if (!confirm("Clear preset " + (slot + 1) + "?")) return;
      send({type: "preset", slot, clear: true});
      presetAction = "Cleared.";
    }));
    if (!p) row.firstChild.style.gridColumn = "1/3";
    return row;
  });
  $("presetList").replaceChildren(...rows);
  if (!allowed) $("presetMessage").textContent = lockedText("load or save presets");
  else if (isLockedText($("presetMessage").textContent)) $("presetMessage").textContent = "";
}
function savePreset(slot) {
  if (!presetsAllowed()) return;
  if (S.presets[slot] && !confirm("Replace preset " + (slot + 1) + "?")) return;
  const pattern = S.selected ?? settings().pattern;
  send({type: "preset", slot, pattern});
  presetAction = "Saved.";
  $("presetMessage").textContent = "Saving…";
}
function loadPreset(p) {
  if (!presetsAllowed() || !S.device) return;
  // Sets the sliders and Torque; a running machine switches, a stopped one waits for Start
  S.selected = p.pattern;
  if (p.torque != null && S.tracking?.on != null && p.torque !== !!S.tracking.on) {
    send({type: "torque", on: p.torque});
    S.tracking.on = p.torque;
  }
  if (patternRuns()) send({type: "play", pattern: p.pattern});
  send({type: "set", speed: p.speed, depth: p.depth, stroke: p.stroke, sensation: p.sensation});
  if (p.tracking && S.tracking?.give != null) send({type: "tracking", ...p.tracking});
  S.lastSet = Date.now();
  Object.assign(S.device, {depth: Math.round(p.depth * 100), stroke: Math.round(p.stroke * 100),
    speed: Math.round(p.speed * 100), sensation: Math.round(p.sensation * 100)});
  $("presetMessage").textContent = patternRuns() ? "Loaded." : "Loaded. Press Start to run it.";
  renderControls(); recompute();
}
let presetAction = "Saved.";
function presetReply(m) {
  $("presetMessage").textContent = m.ok ? presetAction : {invalid: "Choose a pattern first.",
    store_failed: "Saved until the next restart: it could not be stored."}[m.reason] || "Not saved.";
}

// The phase of the Torque pattern, for the chip above the graph
const PHASE_COLORS = {give: "#f5b34238", hold: "#5ab4ff38", retry: "#8b5cf640"};
// Resistance (firmware 2.5): 0% moves freely, at 100% Torque reacts. The
// highest of the last half second, so a short peak can be read.
function noteResistance(m) {
  if (m.resistance == null) { S.resist = null; return; }
  const now = performance.now();
  if (!S.resist || m.resistance >= S.resist.v || now - S.resist.at > 500) S.resist = {v: m.resistance, at: now};
}
const resistNow = now => S.resist && now - S.resist.at < 1500 ? S.resist.v : 0;
function phaseText(now = performance.now()) {
  const t = S.tracking;
  if (!t?.phase) return null;
  switch (t.phase) {
    case "give": return "Giving way " + t.give + " mm";
    case "hold": return "Holding " + Math.max(0, t.hold / 1000 - (now - (S.holdAt ?? now)) / 1000).toFixed(1) + " s";
    case "retry": return "Retry " + t.attempt + (t.attempts >= 6 ? "" : " of " + t.attempts);
    default: return t.limit != null ? "Shorter stroke · " + Math.round(t.limit - S.info.minPosition) + " mm"
      : S.resist ? "Resistance " + resistNow(now) + "%" : "Pushing";
  }
}
function renderChip(now) {
  const show = S.mode === "live" && S.connected && torqueOn() && patternRuns() && !!S.tracking?.phase;
  const chip = $("chip");
  if (chip.hidden !== !show) chip.hidden = !show;
  if (!show) return false;
  const text = phaseText(now), cls = "chip " + (S.tracking.phase !== "push" ? S.tracking.phase : resistNow(now) >= 50 ? "give" : "");
  if (chip.textContent !== text) chip.textContent = text;
  if (chip.className !== cls.trim()) chip.className = cls.trim();
  return true;
}
// ---- Simulation (firmware pattern code compiled to WebAssembly) ----
let loadingSim = false, simFailed = false;
async function loadSim() {
  if (S.recorder || loadingSim) return;
  loadingSim = true;
  simFailed = false;
  $("expTitle").textContent = "Loading simulator…";
  $("stN").textContent = "Loading…";
  try {
    const {default: initRecorder, TrajectoryRecorder} = await import("./trajectory_recorder.js");
    await initRecorder();
    S.recorder = new TrajectoryRecorder();
    $("expTitle").textContent = "Expected trajectory";
    recompute(true);
  } catch (e) {
    console.error(e);
    simFailed = true;
    $("stN").textContent = "Not available";
    $("expTitle").textContent = "Simulator not available";
  } finally {
    loadingSim = false;
  }
}
// Mirror tracking::motion_caps for the slider and the local simulator.
// The controller enforces the limit independently for every client.
// With Torque on, Force (the Torque output) limits the speed of every pattern
function speedLimit() {
  if (!torqueOn()) return 100;
  // Force 1-100% is 12-50% motor output (tracking::force_to_output)
  const output = 120 + Math.floor((((S.tracking.output ?? 100) - 1) * 380 + 49) / 99);
  return Math.floor(100*Math.sqrt(output/1000)+1e-5);
}
// What the sensation slider (x = -100..100) does in each pattern, from
// pattern-engine/src/patterns. scaled() mirrors PatternCtx::scale_sensation.
const scaled = (x, min, max) => min + (max - min) * (x / 100 + 1) / 2;
const steps = (min, max) => x => Math.max(1, Math.floor(scaled(x, min, max) + 1e-9)) + " steps";
const ratio = x => x > 0 ? "+" + x + "% · in faster" : x < 0 ? x + "% · out faster" : "0% · even";
const NO_EFFECT = {name: "Sensation (no effect)", inert: true};
const SENSATION = {
  "Deeper": {name: "Steps", value: steps(2, 22)},
  "Insist": {name: "Steps", value: steps(2, 22)},
  "Jackhammer": {name: "Steps", value: steps(2, 22)},
  "Hammerjack": {name: "Steps", value: steps(2, 22)},
  "Pull": {name: "Steps", value: steps(2, 22)},
  "Push": {name: "Steps", value: steps(2, 22)},
  "Stutter": {name: "Steps & vibration", value: steps(5, 25)},
  "Half'n'Half": {name: "In/out speed ratio", value: ratio},
  "Teasing Pounding": {name: "In/out speed ratio", value: ratio},
  "Humanize": {name: "Variation", value: x => "up to " + Math.floor(scaled(x, 5, 40) + 1e-9) + "%"},
  "Knot": {name: "Knot position", value: x => Math.round(scaled(x, 10, 90)) + "%"},
  "Robo Stroke": {name: "Smooth ↔ robotic", value: x => Math.round(scaled(x, 0, 100)) + "%"},
  "Stop'n'Go": {name: "Pause length", value: x => (Math.floor(scaled(x, 100, 10000) + 1e-9) / 1000).toFixed(1) + " s"},
  "Simple Stroke": NO_EFFECT,
  "None": NO_EFFECT,
};
const sensationMeta = name => SENSATION[name] || {name: "Sensation"};
let lastKey = "";
function recompute(force) {
  if (!S.recorder) return;
  if (S.mode === "live" && (!$("sheet").open || ($("graphsPanel").hidden && $("debugPanel").hidden))) return;
  const s = settings(), speed = Math.min(s.speed, speedLimit(s, s.pattern));
  const key = [S.info.minPosition, S.info.maxPosition, s.pattern, s.depth, s.stroke, speed, s.sensation, S.duration].join();
  if (key === lastKey && !force) return;
  lastKey = key;
  const dt = S.recorder.timestep_ms(), n = Math.round(S.duration * 1000 / dt);
  const r = S.recorder.record(s.pattern, s.depth / 100, s.stroke / 100, speed / 100, s.sensation / 100, n);
  // The recorder works in fractions of the machine range
  const rp = r.position, rv = r.velocity, ra = r.acceleration, m = rp.length;
  r.free();
  const e = {n: m, t: new Float32Array(m), p: new Float32Array(m), v: new Float32Array(m), a: new Float32Array(m), peakV: 0, peakA: 0};
  for (let i = 0; i < m; i++) {
    e.t[i] = i * dt; e.p[i] = S.info.minPosition + rp[i] * span(); e.v[i] = rv[i] * span(); e.a[i] = ra[i] * span();
    e.peakV = Math.max(e.peakV, Math.abs(e.v[i])); e.peakA = Math.max(e.peakA, Math.abs(e.a[i]));
  }
  S.expected = e; S.playT = 0;
  updateStats();
}

// ---- Units ----

function fmtRate(x, unit) { return S.units === "rel" ? `${(x / span()).toFixed(3)} /${unit}` : `${x.toFixed(0)} mm/${unit}`; }
function updateStats() {
  const e = S.expected; if (!e) return;
  $("stVel").textContent = fmtRate(e.peakV, "s");
  $("stAcc").textContent = fmtRate(e.peakA, "s²");
  $("stN").textContent = e.n.toLocaleString();
}

// ---- Controls ----
const SLIDERS = ["depth", "stroke", "speed", "sensation"];
// A failed calibration is over once it is tried again, the other faults need a restart
const canStart = v => !S.stopPending && v.state !== UNKNOWN && (v.state !== FAULTY || v.fault === "homing_failed");
const patternRuns = () => view().state === "active" && S.device?.engine === "playing";
// null: nothing to do now, also while the state is unknown
function playPauseAction() {
  const v = view();
  if (!S.device || !canStart(v)) return null;
  if (v.state === "active" || v.state === "homing") return {type: "pause", label: "Pause"};
  if (v.state === "paused" && (S.selected == null || S.selected === S.device.pattern)) return {type: "resume", label: "Resume"};
  return {type: "play", label: "Start"};
}

function renderPlayPause() {
  renderResistance();
  const live=S.mode==="live", action=playPauseAction();
  const unlocked=S.control && S.connected && !ota.busy;
  // Without control, or in Preview: unless the machine is known to stand still
  S.shownAction=action?.type;
  const v=view(), running=S.connected && v.state!=="ready";
  const showStop=unlocked && live || running || (S.connected && S.stopPending);
  $("fixedPin").hidden = !unlocked || !!S.info.codeChange;
  $("changePin").hidden = !unlocked || !S.info.codeChange;
  $("access").hidden = !!S.key;
  $("forget").hidden = !S.key;
  $("forget").disabled = ota.busy || (S.control && S.status?.motor !== "disabled");
  $("ctrlBtn").hidden=!live || unlocked;
  $("ctrlBtn").disabled=ota.busy || !!S.authPending || !!S.authTimer || (S.connected && !S.info.control);
  $("ctrlBtn").textContent=ota.busy?"Update in progress…":!S.key?"Pair OSSM":!S.connected?"Connect":!S.info.control?"View only":S.heldCode && otherOperator()?"Take over":"Unlock controls";
  $("toggle").hidden=live && !unlocked;
  $("toggle").disabled=live && !action;
  const title=live ? action?.label || (S.stopPending || v.state===UNKNOWN?"Waiting…":"Start") : S.playing ? "Pause" : "Start";
  label("toggle",title==="Pause"?"pause":"play",live ? title : S.playing ? "Pause preview" : "Play preview");
  const hint = S.stopPending ? "Motor off unconfirmed · Check the machine" : !live ? (v.moving ? "OSSM still moving · " + (otherOperator() || "Live") : v.state===UNKNOWN ? "Local preview · OSSM status unknown" : "Local preview only")
    : ota.busy ? "Updating firmware" : !S.key ? "Scan the M5 QR code · Menu → Viewer"
    : !S.connected ? "Check the network and reconnect" : !S.info.control ? "View only · Controls unavailable"
    : S.authPending || S.authTimer ? "Checking access…" : !S.control ? "View only · " + (otherOperator() ? otherOperator()+" controls the OSSM" : "Unlock with your PIN")
    : v.state===UNKNOWN ? "Movement unknown · Waiting for status"
    : v.fault==="homing_failed" ? "Check the machine before retrying calibration"
    : action?.type==="play" && S.status?.homing!=="homed" ? "Start may move the machine to calibrate first"
    : action?.type==="pause" ? "Pause holds position · Motor off releases it" : "";
  $("actionHint").hidden=!hint;
  $("actionHint").textContent=hint;
  $("modeNote").textContent=hint || (live ? "Drag the head to move it manually." : "Preview runs locally.");
  $("stop").hidden=!showStop;
  $("sheetStop").hidden=!(S.connected && S.stopPending) && !running && (!unlocked || S.status?.motor==="disabled");
  label("stop","stop","Motor off");
}
function renderControls(){
  const s=settings(),live=S.mode==="live";
  const sel=$("pattern");
  if(sel.patterns!==S.info.patterns) {
    sel.patterns=S.info.patterns;
    sel.replaceChildren(...sel.patterns.map(p=>new Option(p.name,p.idx)));
  }
  const pattern=live && S.control && S.selected!=null?S.selected:s.pattern;
  sel.value=pattern;
  const meta=S.info.patterns.find(p=>p.idx===pattern);
  $("patternName").textContent=meta?.name || "Choose pattern";
  $("patternDesc").textContent=meta?.description || "";
  // Nothing received: no values either, instead of those of Preview
  const empty=live && !S.device;
  if(empty) $("patternName").textContent="–";
  const locked=live && (!S.device || !canControl());
  sel.disabled=locked;
  const limit=Math.min(cap("speed"),live && s.engine==="manual" && S.selected==null ? 100 : speedLimit(s,pattern));
  $("speed").max=limit;
  $("depth").max=cap("depth");
  $("stroke").max=cap("stroke");
  const feel=sensationMeta(meta?.name);
  if($("sensationName").textContent!==feel.name){
    $("sensationName").textContent=feel.name;
    $("sensation").setAttribute("aria-label",feel.name);
  }
  $("sensation").closest(".fader").classList.toggle("inert",!!feel.inert || empty);
  for(const k of SLIDERS){
    const input=$(k);
    input.value=s[k];input.disabled=locked || (k==="speed" && !limit);fillRange(input);
    let value=s[k]+"%";
    if(k==="speed" && limit<100) value=input.value+"% · max. "+limit+"%";
    if((k==="depth" || k==="stroke") && cap(k)<100) value=input.value+"% · max. "+cap(k)+"%";
    if(k==="sensation" && feel.value) value=feel.value(s[k]);
    if(S.units==="abs" && span()>0 && (k==="depth" || k==="stroke")){
      const percent=k==="depth"?s.depth:Math.min(s.depth,s.stroke);
      value=Math.round(percent*span()/100)+" mm · "+percent+"%"+(cap(k)<100?" · max. "+Math.round(cap(k)*span()/100)+" mm":"");
    }
    $(k+"Val").value=empty?"–":value;
  }
  $("duration").value=S.duration; $("durationV").value=S.duration+" s";fillRange($("duration"));
  $("liveCard").hidden=!live;
  $("reset").disabled=live;
  $("period").textContent=live?"Last 10 s":S.duration+" s";
  $("assembly").classList.toggle("manual",live && canControl());
  for(const m of ["live","preview"]) $(m).setAttribute("aria-pressed",m===S.mode);
  for(const b of $("unitSeg").children) b.setAttribute("aria-pressed",b.dataset.v===S.units);
  label("firmware","firmware","Firmware"+(S.connected && /^\d+\.\d+\.\d+(-[\w.]+)?$/.test(S.info.firmware?.version)?" v"+S.info.firmware.version:"")+ico("arr"));
  renderPlayPause();
  if (limitAsk && (!live || locked)) limitAsk = null;
  if (limitAsk?.ask || !limitAsk) renderLimitAsk();
  renderSafety(); renderName(); renderTuning();
  renderPresets();
  ota.render();
}
for(const mode of ["live","preview"]) $(mode).onclick=()=>{
  if(mode==="preview") loadSim();
  if(S.mode===mode)return;
  if(mode==="preview" && S.device) S.preview={...S.device};
  S.mode=mode; S.playing=mode==="preview"; S.playT=0;
  cancelDrag(); renderControls(); recompute(true);
};
$("unitSeg").onclick = e => {
  const v = e.target.dataset.v; if (!v) return;
  S.units = v; updateStats(); renderControls();
  try { localStorage.setItem("ossm-units", v); } catch (e) {}
};
$("pattern").onchange = e => {
  const idx = +e.target.value;
  if (S.mode === "live" && (!S.device || !canControl())) return;
  if (S.mode === "live") {
    // Switches the running pattern; otherwise Play starts it
    S.selected = idx;
    if (patternRuns()) send({type: "play", pattern: idx});
  } else {
    S.preview.pattern = idx;
  }
  renderControls(); recompute();
};
for (const k of SLIDERS) $(k).oninput = e => {
  const value = +e.target.value;
  if (S.mode === "live" && (!S.device || !canControl())) return;
  const s = settings(), live = S.mode === "live";
  s[k] = value;
  if (live) sendSetting(k, value);
  renderControls(); recompute();
};
for (const k of ["speed", "depth", "stroke"]) watchLimit(k);
// ---- Control ----
function send(message) {
  if (S.ws && S.ws.readyState === 1 && S.session) S.ws.send(S.session.encrypt(JSON.stringify(message)));
}
const pendingSet = {};
function sendSetting(k, value) {
  pendingSet[k] = value / 100;
  S.lastSet = Date.now();
  // At most 10 updates per second
  if (!S.setTimer) S.setTimer = setTimeout(() => {
    if(canControl()) send({type: "set", ...pendingSet});
    for (const key in pendingSet) delete pendingSet[key];
    S.setTimer = null;
  }, 100);
}
// The machine stops if it does not hear from the controlling page for 2 s.
// Browsers slow down timers in background tabs to once a minute, so the
// heartbeat comes from a worker (not slowed down) and from incoming samples.
const PING_MS = 500;
let heartbeat = null;
try {
  heartbeat = new Worker(URL.createObjectURL(new Blob([`setInterval(() => postMessage(0), ${PING_MS})`])));
  heartbeat.onmessage = () => ping();
} catch (e) { setInterval(() => ping(), PING_MS); }
function ping() {
  if (!S.control || performance.now() - S.lastPing < PING_MS * 0.8) return;
  S.lastPing = performance.now();
  send({type: "ping"});
}
// Nothing set before the connection or control was lost is sent after it
function dropPending() {
  cancelDrag();
  clearTimeout(S.setTimer);
  S.setTimer = null;
  for (const key of Object.keys(pendingSet)) delete pendingSet[key];
  for (const edit of [trackingEdit, tuneEdit]) {
    clearTimeout(edit.timer);
    Object.assign(edit, {values: {}, pending: {}, timer: null, at: 0});
  }
  S.lastSet = 0;
  safetyDraft = wizTest = null;
}
function setControl(on) {
  S.control = on;
  if (!on) dropPending();
  S.selected = null;
  S.lastPing = 0;
  if (on) ping();
  renderControls();
  // Not on top of the unlock dialog, which closes first
  if (on) setTimeout(offerGuide, 500);
}
// Who else operates, or "" when nobody does
const otherOperator = () => { const v = view(); return v.you || v.operator === "free" ? "" : OPERATORS[v.operator]; };
// take: also from who operates now, which pauses the machine first. Only because the user said so.
function authenticate(take = false) {
  if (!S.connected || !S.code || !S.info.control || S.authPending || S.control) return;
  S.authPending = true;
  $("accessSubmit").disabled = true;
  renderPlayPause();
  S.taking = take;
  send({type:"auth",code:S.code,client:"viewer",take});
}

$("ctrlBtn").onclick=()=>{
  if (!S.key) return showAccess("pair");
  if (!S.connected) {
    if (!S.ws || S.ws.readyState === WebSocket.CLOSED) connect();
    return;
  }
  if (S.control || !S.info.control || ota.busy) return;
  if (!S.heldCode) return showAccess("unlock");
  if (otherOperator()) return showAccess("take");
  // Nobody else any more
  S.code = S.heldCode; S.authRetries = 0; authenticate();
};
$("toggle").onclick=()=>{
  if(S.mode==="preview"){S.playing=!S.playing;renderPlayPause();return;}
  if(ota.busy)return;
  const action = playPauseAction();
  if (S.mode !== "live" || !S.control || !action) return;
  // The machine changed under the finger: only a pause is right then too
  if (action.type !== S.shownAction && action.type !== "pause") return renderPlayPause();
  if (action.type === "play") send({type: "play", pattern: S.selected ?? settings().pattern});
  else send({type: action.type});
};

// Anyone connected can stop the machine, also without control or a known state
$("stop").onclick=$("sheetStop").onclick=()=>{
  if (!S.connected) return;
  S.stopPending = true;
  send({type:"stop"});
  dropPending();
  renderControls();
};
// The M5 and setup helper put credentials in the URL fragment. Never mix a
// new device's key with the PIN remembered for another device on this host.
const validPin = value => /^[0-9]{6}$/.test(value);
function restoreAccess() {
  const hash = new URLSearchParams(location.hash.slice(1));
  if (location.hash) history.replaceState(null, "", location.pathname);
  let savedKey = "", savedPin;
  try {
    savedKey = localStorage.getItem("ossm-key") || "";
    savedPin = localStorage.getItem("ossm-code");
  } catch {}
  S.keyText = hash.get("key") ?? savedKey;
  S.key = decodeKey(S.keyText);
  S.setup = hash.get("setup") === "1";
  const pin = hash.get("code") ?? (S.keyText === savedKey ? savedPin : null);
  S.code = S.key && validPin(pin) ? pin : null;
  S.codeRemembered = !!S.code && !hash.has("code");
  S.remember = !!S.code && !S.setup;
}
function rememberPin() {
  try {
    if (localStorage.getItem("ossm-key") !== S.keyText) return;
    if (S.remember) localStorage.setItem("ossm-code", S.code);
    else localStorage.removeItem("ossm-code");
  } catch {}
}
function forgetAccess() {
  try {
    if (localStorage.getItem("ossm-key") === S.keyText) {
      localStorage.removeItem("ossm-code");
      localStorage.removeItem("ossm-key");
    }
  } catch {}
  S.key = S.code = S.heldCode = null;
  S.keyText = "";
  S.remember = S.codeRemembered = S.setup = false;
}
const accessOpen = () => $("sheet").open && !$("accessPanel").hidden;
function showAccess(mode, message = "") {
  const pair = mode === "pair", change = mode === "change", take = mode === "take";
  S.accessMode = mode;
  $("accessPanel").reset();
  $("helper").hidden = change || take;
  $("pinLabel").parentNode.hidden = $("rememberRow").hidden = take;
  $("pairFields").hidden = !pair;
  $("accessKey").required = pair;
  $("pin").required = !pair && !take;
  $("repeatRow").hidden = !change;
  $("repeatPin").required = change;
  $("remember").checked = S.remember;
  $("pinLabel").textContent = change ? "New PIN · 6 digits" : pair ? "PIN · optional" : "PIN · 6 digits";
  $("keepWatching").hidden = !take;
  $("keepWatching").disabled = S.authPending;
  $("accessNote").textContent = take ? (otherOperator() || "Another app") + " is in control. If you take over, the OSSM pauses first. This browser then takes control. Press Start to resume." : pair ? "On the M5, open Menu → Viewer. Scan the QR code with your phone to pair." :
    change ? "Choose 6 digits for the controls. Use the new PIN on your other devices too." :
    "Enter the PIN of your OSSM. You can also find it with the pairing helper or on the M5.";
  $("accessSubmit").textContent = take ? "Take over" : pair ? "Pair" : change ? "Save PIN" : "Unlock";
  $("accessSubmit").disabled = !!S.pendingPin || S.authPending;
  $("accessMessage").textContent = message;
  openPanel("access");
  $("heading").textContent = take ? "Take over" : pair ? "Pair OSSM" : change ? "Choose your own PIN" : "Unlock controls";
  if (!pair && !take) $("pin").focus();
}
$("sheet").addEventListener("close", () => $("accessPanel").reset());
$("access").onclick = () => showAccess("pair");
$("changePin").onclick = () => showAccess("change");
$("forget").onclick = () => {
  if (!confirm("Remove the key and PIN of this OSSM from this browser? You will need to pair again.")) return;
  forgetAccess();
  location.reload();
};
$("keepWatching").onclick = () => $("sheet").close();
$("accessPanel").onsubmit = event => {
  event.preventDefault();
  const pin = $("pin").value;
  const error = message => $("accessMessage").textContent = message;
  if (S.accessMode === "pair") {
    const value = $("accessKey").value.trim();
    const link = new URLSearchParams(value.split("#")[1] || "");
    const keyText = link.get("key") || value;
    const key = decodeKey(keyText);
    if (!key) return error("Check the pairing link or access key.");
    S.heldCode = null;
    S.key = key;
    S.keyText = keyText;
    S.code = pin || (validPin(link.get("code")) ? link.get("code") : null);
    S.setup = link.get("setup") === "1";
    S.remember = $("remember").checked;
    S.codeRemembered = false;
    $("sheet").close();
    connect();
  } else if (S.accessMode === "take") {
    if (!S.connected) return error("Wait until the OSSM is connected again.");
    if (S.control || S.authPending) return;
    S.code = S.heldCode;
    S.authRetries = 0;
    $("keepWatching").disabled = true;
    $("accessMessage").textContent = "Pausing the OSSM…";
    authenticate(true);
  } else if (S.accessMode === "unlock") {
    if (!S.connected) return error("Wait until the OSSM is connected again.");
    if (S.control || S.authPending) return;
    S.code = pin;
    S.remember = $("remember").checked;
    S.codeRemembered = false;
    S.authRetries = 0;
    authenticate();
  } else if (S.accessMode === "change") {
    if (pin !== $("repeatPin").value) return error("The PINs do not match.");
    if (!S.control || !S.connected || !S.info.codeChange || ota.busy) return error("Unlock controls first.");
    if (S.pendingPin) return;
    S.pendingPin = {pin, remember: $("remember").checked};
    $("accessSubmit").disabled = true;
    $("accessMessage").textContent = "Saving…";
    send({type:"code",code:pin});
  }
};
function pinReply(m) {
  if (!S.pendingPin) return;
  const {pin, remember} = S.pendingPin;
  S.pendingPin = null;
  if (m.ok) {
    S.code = pin;
    S.remember = remember;
    rememberPin();
  }
  if (!accessOpen() || S.accessMode !== "change") return;
  $("accessSubmit").disabled = false;
  if (m.ok) {
    $("sheet").close();
    setConn("PIN saved", true);
    setTimeout(() => {
      if (S.connected && $("conn").textContent === "PIN saved") setConn("Connected", true);
    }, 2500);
  } else {
    $("accessMessage").textContent = {
      fixed:"The PIN is fixed in this firmware.", moving:"Stop the OSSM before you change the PIN.",
      disconnected:"Connection lost. When you pair again, check which PIN was saved.",
      store_failed:"Saving on the OSSM failed.", invalid:"Use exactly 6 digits."
    }[m.reason] || "The PIN could not be changed.";
  }
}
$("duration").oninput = e => { S.duration = +e.target.value; renderControls(); recompute(); };
$("reset").onclick = () => { S.preview = {...DEFAULTS}; S.duration = DEFAULTS.duration; renderControls(); recompute(); };
for (const cb of document.querySelectorAll("[data-s]")) cb.onchange = () => { S.series[cb.dataset.s] = cb.checked; };

// ---- WebSocket ----
function setConn(text, on) { $("conn").textContent = text; $("conn").className = on ? "status on" : "status off"; }
let reconnect;
// The connection is gone: so is everything the machine said over it
function dropLink() {
  clearTimeout(S.authTimer); S.authTimer = null;
  S.authPending = false;
  $("accessSubmit").disabled = false;
  if (S.pendingPin) pinReply({ok:false,reason:"disconnected"});
  S.connected = false; S.offset = null; S.live = []; S.late = []; S.session = null; S.status = null;
  S.link = noLink(); S.notice = null;
  S.tracking=null; S.tuning=null; S.device=null; S.lastMotion=null; S.resist=null; ota.disconnect();
  setControl(false);
  // These panels show what the machine does and is set to: not from before
  if (["tuningPanel", "resistancePanel"].some(id => !$(id).hidden)) $("sheet").close();
  renderStatus();
}
function connect() {
  clearTimeout(reconnect);
  if (!S.key) {
    setConn("Not paired", false);
    showAccess("pair");
    return;
  }
  const old = S.ws;
  const ws = new WebSocket(`ws://${location.host}/ws`);
  ws.binaryType = "arraybuffer";
  S.ws = ws;
  if (old) { old.close(); dropLink(); }
  // In the words of docs/device-link.md: reconnecting once it was connected, offline when it never was
  setConn(S.wasConnected ? "Reconnecting…" : "Connecting…", false);
  ws.onclose = ev => {
    if (S.ws !== ws) return;
    dropLink();
    if (ev.code === 4001) {
      forgetAccess();
      S.wasConnected = false;
      renderPlayPause();
      setConn("Not paired", false);
      showAccess("pair", "This access key does not match the OSSM.");
      return;
    }
    setConn(S.wasConnected ? "Reconnecting…" : "Offline", false);
    reconnect=setTimeout(connect, 1000);
  };
  ws.onmessage = ev => {
    if (S.ws !== ws) return;
    if (typeof ev.data === "string") {
      // Only the handshake is plain text: the machine sends a salt, the page proves it knows the key
      const m = JSON.parse(ev.data);
      if (m.type !== "handshake" || !m.salt) return;
      S.session = startSession(S.key, m);
      ws.send(S.session.reply);
      return;
    }
    const text = S.session && S.session.decrypt(ev.data);
    if (text === null || text === undefined) { ws.close(); return; } // not from the machine
    handle(JSON.parse(text));
  };
}
// Redraws when the state or the operator changed, also when nothing arrives any more
let shownView = "";
function checkView() {
  const v = view(), key = JSON.stringify([S.connected, v]);
  if (key === shownView) return;
  shownView = key;
  // Reaching for the rod starts over once the state is known again
  if (v.state === UNKNOWN) cancelDrag();
  // The machine runs again: the note about why it stopped is old news
  if (["homing", "active"].includes(v.state)) S.notice = null;
  $("operator").hidden = !S.connected;
  const [, long, name] = (v.state === UNKNOWN ? "Unknown" : v.you ? "You" : OPERATORS[v.operator]).match(/^(OSSM )?(.*)/);
  // "OSSM " only shows where there is room
  $("operatorName").firstChild.textContent = long || "";
  $("operatorName").lastChild.textContent = name;
  // While a slider moves, keep what was just set, like for a state message
  if (v.state !== UNKNOWN && S.control && Date.now() - S.lastSet < 500) renderPlayPause(); else renderControls();
  renderStatus();
}
function checkSilence() {
  const silent = S.connected && Date.now() - S.heard > STALE_MS;
  if (silent === !!S.silent) return;
  S.silent = silent;
  if (S.connected) setConn(silent ? "No response" : "Connected", !silent);
}
function handle(m) {
    S.heard = Date.now();
    if (m.type in S.link) { S.link[m.type] = m; S.link.at[m.type] = Date.now(); }
    if (m.type === "hello") {
      S.connected = S.wasConnected = true; setConn("Connected", true);
      try {
        if (localStorage.getItem("ossm-key") !== S.keyText) localStorage.removeItem("ossm-code");
        localStorage.setItem("ossm-key", S.keyText);
      } catch {}
      S.info = m; setName(m.device?.name, m.device && !/^OSSM [0-9A-F]{4}$/.test(m.device.name)); $("stFw").textContent = `protocol ${m.protocol}`; renderControls(); recompute(true);
      S.authRetries = 3; authenticate();
    } else if (m.type === "machine") {
      checkView();
    } else if (m.type === "preset") {
      if ("ok" in m) presetReply(m);
      else { S.presets[m.slot] = m.empty ? null : m; renderPresets(); }
    } else if (m.type === "name") {
      if ("ok" in m) { $("nameMessage").textContent = m.ok ? "Saved." : "The OSSM does not take this name."; renderName(); }
      else setName(m.name, m.own);
    } else if (m.type === "limits") {
      if ("ok" in m) limitRaised(m) || limitsReply(m);
      else {
        const pct = x => Math.round(x * 100);
        S.limits = {speed: pct(m.speed), depth: pct(m.depth), stroke: pct(m.stroke), acceleration: pct(m.acceleration)};
        renderControls(); recompute();
      }
    } else if (m.type === "tuning") {
      if ("ok" in m) tuningReply(m);
      else { S.tuning = tuningState(m); renderTuning(); offerGuide(); }
    } else if (m.type === "tracking") {
      $("trackingMessage").textContent=m.ok?"":"Not applied. Unlock controls and try again.";
    } else if (m.type === "update") {
      ota.reply(m);
    } else if (m.type === "code") {
      pinReply(m);
    } else if (m.type === "auth") {
      S.authPending = false;
      $("accessSubmit").disabled = false;
      if (m.ok) {
        S.heldCode = null;
        setControl(true);
        rememberPin();
        if (S.setup && S.info.codeChange) showAccess("change");
        else if (accessOpen()) $("sheet").close();
        S.setup = false;
      } else if (m.reason === "busy" && S.authRetries > 0 && !otherOperator()) {
        // After a reconnect the old connection holds control until the machine notices it is gone (2 s)
        S.authRetries--;
        S.authTimer = setTimeout(() => { S.authTimer = null; authenticate(S.taking); }, 1500);
        renderPlayPause();
      } else {
        const quiet = S.codeRemembered && !S.taking && m.reason !== "code";
        // The PIN is right, someone else is in control: taking over needs no PIN again
        const held = m.reason === "busy" || m.reason === "moving";
        S.heldCode = held ? S.code : null;
        if (m.reason === "code") { S.remember = false; rememberPin(); }
        S.code = null; S.codeRemembered = false; setControl(false);
        // A remembered code that meets another controlling page just leaves this one watching
        if (!quiet) showAccess(held ? "take" : "unlock", held && !S.taking ? "" : {moving: "The OSSM did not stand still in time. Try again.", code: "Wrong PIN.", busy: "Another app has control.", disabled: "Controls are disabled."}[m.reason] || "Control refused.");
      }
    } else if (m.type === "control" && m.state === "lost") {
      // The machine stopped: take control back so the buttons stay, but do not restart it
      pinReply({ok:false});
      setControl(false);
      S.notice = "connection was lost";
      renderControls();
      S.authRetries = 3; authenticate();
    } else if (m.type === "control" && m.state === "taken") {
      // Not back by itself: the other one said so
      pinReply({ok:false});
      S.heldCode = S.code; S.code = null;
      setControl(false);
      S.notice = "taken over by the " + (OPERATORS[m.by] || OPERATORS.app).replace(/^An/, "an").replace(/^the /i, "");
      renderControls();
    } else if (m.type === "error") {
      pinReply({ok:false});
      console.warn("OSSM:", m.message);
    } else if (m.type === "status") {
      S.status = m;
      // A stale ready/paused view cannot acknowledge a motor-off request.
      if (S.stopPending && m.motor === "disabled") {
        S.stopPending = false;
        renderControls();
      }
      ota.status(); renderPlayPause();
      // Homing measured the rail: its usable range replaces the one from hello
      if (m.maxPosition > m.minPosition && (m.minPosition !== S.info.minPosition || m.maxPosition !== S.info.maxPosition)) {
        S.info.minPosition = m.minPosition; S.info.maxPosition = m.maxPosition;
        renderControls(); recompute(true);
      }
      renderStatus(); checkView();
    } else if (m.type === "motion") {
      ping();
      const now = performance.now(), dev = m.t / 1000;
      S.offset = S.offset === null ? now - dev : Math.min(S.offset + 0.001, now - dev);
      S.live.push({t: dev, p: m.measured ?? m.position, v: m.velocity, a: m.acceleration, ph: S.tracking?.phase});
      S.late.push(now - S.offset - dev);
      if (S.late.length > LATE_WINDOW) S.late.shift();
      while (S.live.length && S.live[0].t < dev - (LIVE_WINDOW_S + 1) * 1000) S.live.shift();
      S.count++;
      if (m.recovering && S.dragging) cancelDrag();
      S.lastMotion = m;
      countLag(m);
      noteResistance(m);
    } else if (m.type === "state") {
      if (m.tracking?.phase === "hold" && S.tracking?.phase !== "hold") S.holdAt = performance.now();
      S.tracking=trackingState(m.tracking);
      const pct = x => Math.round(x * 100);
      S.device = {
        // Keep showing the last pattern while the engine is idle
        pattern: m.pattern ?? m.last ?? (S.device ? S.device.pattern : 0),
        depth: pct(m.depth), stroke: pct(m.stroke), speed: pct(m.speed), sensation: pct(m.sensation),
        engine: m.engine,
      };
      checkView();
      if ((m.engine === "playing" || m.engine === "paused") && m.pattern === S.selected) S.selected = null;
      if (m.engine !== "manual" && m.engine !== "homing" && !S.dragging) S.target = null;
      // While controlling, keep what was just set until the machine confirms it
      if (S.control && Date.now() - S.lastSet < 500) {
        renderPlayPause();
        return;
      }
      if (S.mode === "live") { renderControls(); recompute(); } else renderPlayPause();
      offerGuide();
    }
}
const MOTOR = {disabled: "Off", enabled: "On", ready: "Ready", moving: "Moving", stopping: "Stopping", paused: "Paused"};
const HOMING = {not_homed: "Not calibrated", homing: "Calibrating…", homed: "Calibrated", failed: "Calibration failed"};
const FAULT = {homing_failed: "Calibration failed", tracking:"Tracking fault · check the motor and restart", motor_unresponsive: "Motor not responding", motor_power_cycle: "Restart the motor", board_setup: "Board fault"};
function renderStatus() {
  const m = known() ? S.status : null, set = (id, text, cls = "") => { $(id).textContent = text; $(id).className = cls; };
  if (!m) {
    for (const id of ["stMotor", "stHoming", "stFault", "stTorque", "stPos", "stMeasured", "stError", "stResist", "stAmps", "stRecovery", "stUptime", "stReset", "stHeap", "stClients"]) set(id, "–");
    set("stSecure", S.session ? "securing…" : "–");
    return;
  }
  set("stMotor", MOTOR[m.motor] || m.motor);
  const homing = HOMING[m.homing] || m.homing;
  set("stHoming", m.homing === "homed" && m.homingMs ? `${homing} (${(m.homingMs / 1000).toFixed(1)} s)` : homing,
    m.homing === "homed" ? "good" : m.homing === "failed" ? "warn" : "");
  set("stFault", m.fault ? (FAULT[m.fault] || m.fault) : "None", m.fault ? "warn" : "good");
  set("stTorque", `${Math.round(m.torque * 100)}%`);
  const lm = S.lastMotion;
  set("stMeasured", lm?.measured != null ? ((lm.measured-S.info.minPosition).toFixed(1)+" mm") : "–");
  set("stError", lm?.errorMm != null ? (lm.errorMm.toFixed(1)+" mm") : "–");
  set("stResist", lm?.resistance != null ? lm.resistance+"%" : "–");
  set("stAmps", lm?.currentA != null ? (lm.currentA.toFixed(2)+" A") : "–");
  const phase = S.tracking?.phase && (S.tracking.phase !== "push" || S.tracking.limit != null) ? phaseText() : null;
  set("stRecovery", m.fault==="tracking" ? "Blocked" : phase || (lm?.recovering ? "Active" : "Inactive"));
  set("stPos", lm ? `${(lm.position - S.info.minPosition).toFixed(1)} mm` : "–");
  const duration = s => s >= 3600 ? `${Math.floor(s / 3600)} h ${Math.floor(s / 60) % 60} min` : `${Math.floor(s / 60)} min ${s % 60} s`;
  set("stUptime", duration(m.uptime));
  // Why the machine restarted last time; after a crash also how long it ran and how low memory got
  const r = m.lastReset, crashed = r && ["panic", "watchdog", "brownout", "glitch"].includes(r.reason);
  set("stReset", r ? (r.reason === "power_on" ? "Power on" : r.reason) + (r.uptime != null ? ` after ${duration(r.uptime)}` : "") + (crashed && r.heapMin != null ? ` · ${(r.heapMin / 1024).toFixed(1)} KB free at least` : "") : "–", crashed ? "warn" : "");
  // The message of the panic that caused the last restart; the backtrace decodes with the firmware ELF
  const p = S.info.lastPanic;
  $("lblPanic").hidden = $("stPanic").hidden = !p;
  if (p) { set("stPanic", p.message, "warn"); $("stPanic").title = `Backtrace: ${p.backtrace.join(" ")}`; }
  set("stHeap", m.heapFree != null ? `${(m.heapFree / 1024).toFixed(1)} KB · lowest ${(m.heapMin / 1024).toFixed(1)} KB` : "–", m.heapMin != null && m.heapMin < 16384 ? "warn" : "");
  set("stClients", `${m.clients}${m.control === "other" ? " · another app controls" : ""}`);
  set("stSecure", "🔒 encrypted", "good");
}
setInterval(() => { if (S.status && $("sheet").open && !$("debugPanel").hidden) renderStatus(); }, 250);

// ---- Drawing helpers ----
function fit(c) {
  const r = c.getBoundingClientRect(), d = devicePixelRatio || 1;
  if (c.width !== Math.round(r.width * d) || c.height !== Math.round(r.height * d)) {
    c.width = Math.round(r.width * d); c.height = Math.round(r.height * d);
  }
  const ctx = c.getContext("2d"); ctx.setTransform(d, 0, 0, d, 0, 0); ctx.clearRect(0, 0, r.width, r.height);
  return [ctx, r.width, r.height];
}
function interp(t, ts, key, n) {
  // binary search in typed or object arrays
  let lo = 0, hi = n - 1;
  if (t <= ts(0)) return key(0);
  if (t >= ts(hi)) return key(hi);
  while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (ts(mid) <= t) lo = mid; else hi = mid; }
  const k = (t - ts(lo)) / (ts(hi) - ts(lo) || 1);
  return key(lo) + (key(hi) - key(lo)) * k;
}

/** Chart in the style of the web simulator. pts(i) -> {t (ms), p, v, a} */
function drawChart(canvas, n, pts, t0, t1, labelOffset, cursor) {
  const [ctx, w, h] = fit(canvas);
  const L = 44, R = 10, T = 8, B = 22, pw = w - L - R, ph = h - T - B;
  const X = t => L + (t - t0) / (t1 - t0) * pw;
  ctx.font = "11px system-ui"; ctx.fillStyle = css("--dim"); ctx.strokeStyle = css("--grid"); ctx.lineWidth = 1;
  // Y grid (position)
  const rel = S.units === "rel", top = rel ? 1 : span(), step = rel ? 0.2 : (span() > 120 ? 40 : 20);
  ctx.textAlign = "right"; ctx.textBaseline = "middle";
  for (let y = 0; y <= top + 1e-9; y += step) {
    const py = T + ph - y / top * ph;
    ctx.beginPath(); ctx.moveTo(L, py); ctx.lineTo(L + pw, py); ctx.stroke();
    ctx.fillText(rel ? y.toFixed(1) : y.toFixed(0), L - 6, py);
  }
  // X grid
  const dur = (t1 - t0) / 1000, xs = dur <= 6 ? 1 : dur <= 12 ? 2 : dur <= 30 ? 5 : 10;
  ctx.textAlign = "center"; ctx.textBaseline = "top";
  for (let s = Math.ceil((t0 / 1000 - labelOffset) / xs) * xs; s <= (t1 / 1000 - labelOffset) + 1e-9; s += xs) {
    const px = X((s + labelOffset) * 1000);
    ctx.beginPath(); ctx.moveTo(px, T); ctx.lineTo(px, T + ph); ctx.stroke();
    ctx.fillText(`${Math.round(s)}s`, px, T + ph + 5);
  }
  ctx.save(); ctx.translate(11, T + ph / 2); ctx.rotate(-Math.PI / 2); ctx.textAlign = "center"; ctx.textBaseline = "middle";
  ctx.fillText(rel ? "Position" : "Position (mm)", 0, 0); ctx.restore();
  if (n < 2) return;
  // Series: position on its own axis, velocity/acceleration scaled to their peak
  let peakV = 1e-9, peakA = 1e-9;
  for (let i = 0; i < n; i++) { const q = pts(i); peakV = Math.max(peakV, Math.abs(q.v)); peakA = Math.max(peakA, Math.abs(q.a)); }
  const Y = {
    p: q => T + ph - (q.p - S.info.minPosition) / span() * ph,
    v: q => T + ph / 2 - q.v / peakV * ph / 2,
    a: q => T + ph / 2 - q.a / peakA * ph / 2,
  };
  ctx.save(); ctx.beginPath(); ctx.rect(L, T, pw, ph); ctx.clip();
  for (const [k, color, lw, alpha] of [["a", "--acc", 1, .8], ["v", "--vel", 1, .9], ["p", "--accent", 2, 1]]) {
    if (!S.series[k]) continue;
    ctx.strokeStyle = css(color); ctx.lineWidth = lw; ctx.globalAlpha = alpha; ctx.beginPath();
    for (let i = 0; i < n; i++) { const q = pts(i), x = X(q.t), y = Y[k](q); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); }
    ctx.stroke();
  }
  ctx.globalAlpha = 1;
  if (cursor !== undefined) {
    ctx.strokeStyle = css("--fg"); ctx.globalAlpha = .35; ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.moveTo(X(cursor), T); ctx.lineTo(X(cursor), T + ph); ctx.stroke();
  }
  ctx.restore();
}

// SVG coordinates always match the rail, regardless of phone width.
const machine = $("assembly");
const clamp = x => Math.max(0, Math.min(1, x));
// Keep the motor and grip at their natural proportions. A short phone
// viewport needs a wider SVG coordinate range, not a stretched motor.
const rail = {right:230, length:200, hit:32};
const railX = fraction => rail.right - fraction * rail.length;
function layoutRail(width, height) {
  if (!width || !height) return;
  const mobile = getComputedStyle(machine).getPropertyValue("--wide-rail").trim() === "1";
  const scale = Math.min(width / (mobile ? 410 : 350), height / 108);
  // Cap the 84-unit housing at 134 CSS px on desktop. Extra width extends the rail.
  const viewWidth = mobile ? width / scale : Math.max(350, width / 1.6);
  // 98 SVG units from the resting grip to the far edge of the housing.
  rail.right = viewWidth - (mobile ? 98 + 10 / scale : 120);
  rail.length = rail.right - (mobile ? 22 / scale : 30);
  rail.hit = mobile ? Math.max(32, 22 / scale) : 32;
  machine.setAttribute("viewBox", `0 0 ${viewWidth} 108`);
  for (const id of ["motor", "motorShadow"])
    $(id).setAttribute("transform", `translate(${rail.right - 230} 0)`);
  $("ruler").setAttribute("transform", `translate(${railX(1)} 0) scale(${rail.length / 200} 1) translate(-30 0)`);
  $("shaft").setAttribute("width", viewWidth - 20);
  $("shine").setAttribute("d", `M9 42h${viewWidth - 36}`);
}
new ResizeObserver(([entry]) => {
  cancelDrag();
  layoutRail(entry.contentRect.width, entry.contentRect.height);
}).observe(machine);
function drawMachine(position) {
  const d = settings(), end = railX(d.depth / 100), start = railX(Math.max(0, d.depth - d.stroke) / 100);
  $("zone").setAttribute("x", end);
  $("zone").setAttribute("width", start - end);
  $("limits").setAttribute("d", `M${end} 12v70 M${start} 12v70`);
  $("travel").setAttribute("d", `M${end} 88H${start}`);
  S.tip = railX(clamp((position - S.info.minPosition) / span()));
  $("rod").setAttribute("transform", `translate(${S.tip + 6} 0)`);
}
const canDrag = () => S.mode === "live" && !S.lastMotion?.recovering && S.device && canControl() && view().state !== FAULTY;
function point(ev) {
  return new DOMPoint(ev.clientX,ev.clientY).matrixTransform(machine.getScreenCTM().inverse());
}
let moveTimer, pointer;
function cancelDrag() {
  clearTimeout(moveTimer);
  moveTimer = pointer = S.target = null;
  S.dragging = false;
}
function move() {
  moveTimer = null;
  if (canDrag() && S.dragging) send({type:"move",position:S.target});
}
machine.onpointerdown = ev => {
  if (!canDrag() || !ev.isPrimary || ev.button !== 0 || S.tip == null) return;
  const p = point(ev);
  if (Math.abs(p.x-S.tip)>rail.hit || Math.abs(p.y-47)>Math.max(44,rail.hit)) return;
  pointer = ev.pointerId;
  machine.setPointerCapture(pointer);
  S.dragging = true;
  S.grabOffset = p.x-S.tip;
  ev.preventDefault();
};
machine.onpointermove = ev => {
  if (!S.dragging || pointer !== ev.pointerId) return;
  S.target = clamp((rail.right-point(ev).x+S.grabOffset)/rail.length);
  if (!moveTimer) moveTimer = setTimeout(move,50);
};
machine.onpointerup = ev => {
  if (pointer !== ev.pointerId) return;
  clearTimeout(moveTimer);
  if (S.target != null) move();
  cancelDrag();
};
machine.onpointercancel = machine.onlostpointercapture = cancelDrag;

// The overview is capped at one point per pixel. Full series are drawn
// only while the graph dialog is open.
function overview(n, pts, start, end, cursor) {
  const [ctx,w,h] = fit($("plot"));
  if (!w || !h || !n || end<=start) return;
  const x = t => (t-start)/(end-start)*(w-12);
  const y = p => h-6-clamp((p-S.info.minPosition)/span())*(h-12);
  const stride = Math.max(1,Math.ceil(n/w));
  // Torque: give way, hold and retry as bands
  for (let i=0;i<n-1;i+=stride) {
    const q=pts(i), color=q.ph && PHASE_COLORS[q.ph];
    if (!color) continue;
    const next=pts(Math.min(n-1,i+stride));
    ctx.fillStyle=color;
    ctx.fillRect(x(q.t),0,x(next.t)-x(q.t)+0.6,h);
  }
  ctx.strokeStyle = css("--purple");
  ctx.lineWidth = 2;
  ctx.lineJoin = "round";
  ctx.beginPath();
  for (let i=0;i<n;i+=stride) {
    const q=pts(i);
    ctx.lineTo(x(q.t),y(q.p));
  }
  const last = pts(n-1);
  ctx.lineTo(x(last.t),y(last.p));
  ctx.stroke();
  ctx.lineTo(x(last.t),h);
  ctx.lineTo(x(pts(0).t),h);
  const gradient = ctx.createLinearGradient(0,0,0,h);
  gradient.addColorStop(0,css("--violet"));
  gradient.addColorStop(1,"transparent");
  ctx.globalAlpha=.4;
  ctx.fillStyle=gradient;
  ctx.fill();
  ctx.globalAlpha=1;
  ctx.fillStyle=css("--purple");
  ctx.beginPath();
  ctx.arc(x(cursor?.t ?? last.t),y(cursor?.p ?? last.p),3.5,0,2*Math.PI);
  ctx.fill();
}
// ---- Main loop ----
// Plays the live samples late enough that nearly all of them have arrived: the 99th
// percentile of the recent lateness plus a margin. The delay grows quickly and shrinks
// slowly; both change the playback speed a little instead of jumping.
function adaptDelay(now, dt) {
  if (now - S.delayT > 250 && S.late.length > 50) {
    S.delayT = now;
    const sorted = [...S.late].sort((a, b) => a - b);
    S.delayTarget = Math.min(DELAY_MAX_MS, Math.max(DELAY_MIN_MS, sorted[Math.floor(sorted.length * 0.99)] + 25));
  }
  if (S.delayTarget === undefined) return;
  const diff = S.delayTarget - S.delay, step = Math.min(dt, 100);
  S.delay += diff > 0 ? Math.min(diff, step * 0.25) : Math.max(diff, -step * 0.03);
}
// The machine state in words, never the last one when it is too old
function stateText(v) {
  const engine=S.device?.engine;
  switch(v.state) {
    case "fault": return FAULT[v.fault] || "Motor fault";
    case "homing": return "Calibrating…";
    case "active": return engine==="manual"?"Manual":engine!=="playing" && S.lastMotion?.phase==="stopping"?"Stopping…":"Moving";
    case "paused": return S.notice?"Paused · "+S.notice:"Paused";
    case "ready": return engine==="ready"?"Ready":"Stopped";
    default: return "Status unknown";
  }
}
function frame() {
  requestAnimationFrame(frame);
  const now=performance.now(), dt=now-S.lastFrame;
  if(dt<1000/40) return;
  S.lastFrame=now;
  if(now-S.rateT>=1000) {
    $("stRate").textContent=Math.round(S.count*1000/(now-S.rateT))+" · "+Math.round(S.delay)+" ms";
    S.count=0; S.rateT=now;
  }
  const expanded=$("sheet").open && !$("graphsPanel").hidden;
  const e=S.expected, live=S.mode==="live";
  let pos=S.info.minPosition, cursor;
  const expected=i=>({t:e.t[i],p:e.p[i],v:e.v[i],a:e.a[i]});
  checkView(); checkSilence();
  const v=view();
  let state;
  if(live) {
    const L=S.live;
    adaptDelay(now,dt);
    const end=S.offset===null ? 0 : now-S.offset-S.delay;
    const start=end-LIVE_WINDOW_S*1000;
    let n=L.length;
    while(n && L[n-1].t>end) n--;
    if(n) pos=interp(end,i=>L[i].t,i=>L[i].p,L.length);
    overview(n,i=>L[i],start,end);
    if(expanded)drawChart($("liveChart"),n,i=>L[i],start,end,end/1000);
    state=stateText(v);
  } else {
    state=S.playing?"Preview running":"Preview paused";
    if(e?.n){
      const total=e.t[e.n-1];
      if(S.playing && total) S.playT=(S.playT+dt)%total;
      cursor=S.playT;
      pos=interp(cursor,i=>e.t[i],i=>e.p[i],e.n);
      overview(e.n,expected,0,total,{t:cursor,p:pos});
    } else state=simFailed?"Tap Preview to reload":"Loading preview…";
    if(v.state==="active" || v.state==="homing") state="OSSM active";
    else if(S.connected && (v.state===UNKNOWN || v.state===FAULTY)) state=stateText(v);
  }
  if(!renderChip(now) && live && v.state==="active" && S.lastMotion?.recovering) state="Torque · Limited tracking";
  if($("state").textContent!==state) $("state").textContent=state;
  $("dot").style.background=v.fault?"var(--red)":(live?v.state!==UNKNOWN:S.playing)?"var(--green)":"var(--quiet)";
  $("visual").classList.toggle("unknown",live && v.state===UNKNOWN);
  drawMachine(pos);
  if(expanded && e?.n) drawChart($("expChart"),e.n,expected,0,e.t[e.n-1],0,cursor);
}
restoreAccess();
renderControls();
connect();
requestAnimationFrame(frame);

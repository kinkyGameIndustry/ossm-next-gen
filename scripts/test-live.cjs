// Run with Playwright available to Node after cargo test -p web-telemetry.
// Pass the generated index.html to exercise the exact firmware bundle.
// SHOTS=<folder> saves screenshots of the phone and desktop layouts there.
const {chromium} = require("playwright");
const {spawn} = require("node:child_process");
const assert = require("node:assert/strict");
const {readFileSync} = require("node:fs");
const {resolve} = require("node:path");
const {pathToFileURL} = require("node:url");
const {once} = require("node:events");
const key = "A".repeat(43), url = "http://127.0.0.1:18796/";

async function live(browser, fixed) {
  const page = await browser.newPage({viewport:{width:360,height:640},hasTouch:true,isMobile:true});
  page.setDefaultTimeout(5000);
  const errors = [], requests = [];
  page.on("pageerror", e => { errors.push(e); console.error(e); });
  page.on("request", r => requests.push(new URL(r.url()).pathname));
  const bundle = process.argv[2] !== "--fixed-code" && process.argv[2];
  if (bundle) await page.route(url, route =>
    route.fulfill({path:resolve(bundle),contentType:"text/html"}));
  const click = id => page.locator("#"+id).tap();
  const fill = (id, value) => page.fill("#"+id, value);
  const visible = id => page.waitForSelector("#"+id+":visible");
  const saved = () => page.evaluate(() => localStorage.getItem("ossm-code"));
  await page.goto(url+"#key="+key+"&code=123456&setup=1");
  if (fixed) {
    await visible("stop");
    await click("options");
    await visible("fixedPin");
    assert(await page.isHidden("#changePin"));
    assert.deepEqual(errors,[]);
    console.log("Fixed PIN build passed");
    return;
  }
  await visible("repeatPin");
  assert.equal(page.url(),url);
  assert.equal(await saved(),null);
  if (bundle) assert.deepEqual(requests, ["/"]);
  assert(!requests.some(r => r.includes("trajectory")));
  await fill("pin","000032");
  await fill("repeatPin","000033");
  await click("accessSubmit");
  await page.waitForSelector("#accessMessage:text('do not match')");
  await fill("repeatPin","000032");
  await click("remember");
  await click("accessSubmit");
  await page.waitForSelector("#accessMessage:text('Stop the OSSM')");
  assert.equal(await saved(),null);
  await click("sheetStop");
  await page.waitForSelector("#sheetStop",{state:"hidden"});
  await click("accessSubmit");
  await page.waitForSelector("#sheet",{state:"hidden"});
  assert.equal(await saved(),"000032");
  await page.reload();
  await visible("stop");
  await click("toggle");
  await page.waitForSelector("#state:text('Moving')");
  await click("toggle");
  await page.waitForSelector("#state:text('Paused')");
  await page.waitForSelector("#toggle:text('Resume')");
  await page.selectOption("#pattern","1");
  await page.waitForSelector("#toggle:text('Start')");
  // Allow another state message from the mock to arrive before starting.
  await page.waitForTimeout(500);
  assert.equal(await page.textContent("#state"), "Paused");
  assert.equal(await page.inputValue("#pattern"), "1");
  await click("toggle");
  await page.waitForSelector("#state:text('Moving')");
  assert.equal(await page.inputValue("#pattern"), "1");
  await click("stop");
  await page.waitForSelector("#state:text('Stopped')");
  // Torque: a switch for every pattern, "When it meets resistance" while on
  await visible("res");
  assert.equal(await page.getAttribute("#torqueSeg [data-v=off]","aria-pressed"),"true");
  assert(await page.isHidden("#resHead"));
  await page.locator("#torqueSeg [data-v=on]").tap();
  await visible("resHead");
  // Collapsed on a small phone, so Start and Stop stay in view
  await page.waitForSelector("#resHead[aria-expanded=false]");
  assert(await page.isHidden("#profiles"));
  assert(await page.locator("#stop").isVisible());
  await click("resHead");
  await visible("profiles");
  const text = id => page.textContent("#"+id);
  const pressed = selector => page.getAttribute(selector,"aria-pressed");
  const slide = (id, value) => page.locator("#"+id).evaluate((el,v)=>{
    el.value=v; el.dispatchEvent(new Event("input"));
  },value);
  assert.equal(await text("resSummary"),"Balanced");
  assert.equal(await pressed("#profiles [data-v=Balanced]"),"true");
  assert.equal(await text("r_giveVal"),"12 mm");
  assert.equal(await text("r_holdVal"),"1.0 s");
  assert.equal(await text("r_attemptsVal"),"3");
  await page.locator("#profiles [data-v=Soft]").tap();
  assert.equal(await text("resSummary"),"Soft");
  assert.equal(await text("r_giveVal"),"25 mm");
  assert.equal(await text("r_holdVal"),"2.0 s");
  // Still Soft once the machine confirmed it
  await page.waitForTimeout(900);
  assert.equal(await text("resSummary"),"Soft");
  assert.match(await text("profileDesc"),/turns around/);
  await slide("r_give",0);
  assert.equal(await text("r_giveVal"),"stay where pushed");
  assert.equal(await text("resSummary"),"Custom");
  assert.equal(await text("profileDesc"),"Your own settings.");
  await slide("r_attempts",6);
  assert.equal(await text("r_attemptsVal"),"keep trying");
  await click("resistance");
  await visible("resistancePanel");
  assert.equal(await text("heading"),"Torque · Advanced");
  assert.equal(await pressed("#rforce [data-v=same]"),"true");
  assert.equal(await pressed("#after [data-v=reverse]"),"true");
  await page.locator("#after [data-v=pause]").tap();
  await slide("r_output",40);
  await slide("r_rspeed",15);
  await slide("r_creep",0);
  assert.equal(await text("r_creepVal"),"off");
  assert.equal(await text("r_detectVal"),"350 ms");
  await page.waitForTimeout(900);
  assert.equal(await pressed("#after [data-v=pause]"),"true");
  assert.equal(await text("r_outputVal"),"40%");
  await click("advDone");
  await page.waitForSelector("#sheet",{state:"hidden"});
  // Kept by the machine, and the open card by this browser
  await page.reload();
  await visible("stop");
  assert.equal(await page.getAttribute("#torqueSeg [data-v=on]","aria-pressed"),"true");
  await visible("profiles");
  assert.equal(await text("resSummary"),"Custom");
  assert.equal(await text("r_giveVal"),"stay where pushed");
  assert.equal(await text("r_attemptsVal"),"keep trying");
  await click("options");
  await click("resistanceOption");
  assert.equal(await text("r_rspeedVal"),"15 mm/s");
  assert.equal(await pressed("#after [data-v=pause]"),"true");
  await click("close");
  const noSideScroll = () => page.evaluate(() =>
    document.documentElement.scrollWidth <= innerWidth && document.getElementById("screen").scrollWidth <= document.getElementById("screen").clientWidth);
  assert(await noSideScroll());
  if (process.env.SHOTS) await page.screenshot({path: resolve(process.env.SHOTS, "live-360.png"), fullPage: true});
  // The phase of a running Torque pattern, from the mock's scripted resistance
  await page.locator("#profiles [data-v=Balanced]").tap();
  await page.waitForTimeout(400);
  await click("toggle");
  await page.waitForSelector("#chip:text('Resistance 0%')",{timeout:8000});
  await page.waitForSelector("#chip:text('Giving way 12 mm')",{timeout:5000});
  assert.equal(await page.getAttribute("#chip","class"),"chip give");
  await page.waitForSelector("#chip:text('Holding')");
  await page.waitForSelector("#chip:text('Retry 1 of 3')");
  assert(await noSideScroll());
  await click("debug");
  await page.waitForSelector("#stRecovery:text-matches('Retry|Giving|Holding')");
  await click("close");
  await click("stop");
  await page.waitForSelector("#state:text('Stopped')");
  assert(await page.isHidden("#chip"));
  // With Torque on, Force (40%) limits the speed of every pattern
  const maxSpeed = () => page.getAttribute("#speed","max");
  assert.equal(await maxSpeed(),"51");
  assert.match(await page.textContent("#speedVal"),/max. 51%/);
  assert.equal(await text("r_outputVal"),"40%");
  await page.selectOption("#pattern",{label:"Stop'n'Go"});
  assert.equal(await page.textContent("#sensationName"),"Pause length");
  assert.equal(await maxSpeed(),"51");
  await page.selectOption("#pattern",{label:"Simple Stroke"});
  assert.equal(await page.textContent("#sensationName"),"Sensation (no effect)");
  assert(await page.locator(".fader:has(#sensation)").evaluate(el=>el.classList.contains("inert")));
  assert(!(await page.locator("#pattern option").allTextContents()).includes("Torque"));
  // Off: the full speed, and the resistance settings out of the way
  await page.locator("#torqueSeg [data-v=off]").tap();
  assert.equal(await maxSpeed(),"100");
  assert(await page.isHidden("#profiles"));
  await page.waitForTimeout(900);
  assert.equal(await page.getAttribute("#torqueSeg [data-v=off]","aria-pressed"),"true");
  await click("preview");
  await page.waitForFunction(() => /^\d/.test(document.querySelector("#stN").textContent));
  const sensation = value => page.locator("#sensation").evaluate((el,v)=>{
    el.value=v; el.dispatchEvent(new Event("input"));
  },value);
  const shows = async (pattern, name, value) => {
    await page.selectOption("#pattern",{label:pattern});
    assert.equal(await page.textContent("#sensationName"),name);
    assert.equal(await page.textContent("#sensationVal"),value);
  };
  await sensation(50);
  await shows("Deeper","Steps","17 steps");
  await shows("Stutter","Steps & vibration","20 steps");
  await shows("Stop'n'Go","Pause length","7.5 s");
  await shows("Half'n'Half","In/out speed ratio","+50% · in faster");
  await shows("Knot","Knot position","70%");
  await page.selectOption("#pattern",{label:"Simple Stroke"});
  assert.equal(await maxSpeed(),"100");
  assert(await page.isEnabled("#speed"));
  await click("graphs");
  await visible("expChart");
  await click("close");
  await click("debug");
  await visible("stN");
  assert.equal(requests.filter(r=>r.endsWith(".wasm")).length,1);
  await click("close");
  await click("live");
  await click("options");
  await click("changePin");
  await fill("pin","234567");
  await fill("repeatPin","234567");
  await click("remember");
  await click("accessSubmit");
  await page.waitForSelector("#sheet",{state:"hidden"});
  assert.equal(await saved(),null);
  await page.reload();
  await page.waitForSelector("#conn.on");
  await click("ctrlBtn");
  await fill("pin","000032");
  await click("accessSubmit");
  await page.waitForSelector("#accessMessage:text('Wrong PIN')");
  await fill("pin","234567");
  await click("accessSubmit");
  await visible("stop");
  await click("options");
  page.once("dialog", dialog => dialog.accept());
  await click("forget");
  await visible("accessKey");
  assert.equal(await page.evaluate(()=>localStorage.getItem("ossm-key")),null);
  await fill("accessKey","invalid");
  await click("accessSubmit");
  await page.waitForSelector("#accessMessage:text('Check the pairing')");
  await fill("accessKey","B".repeat(43));
  await click("accessSubmit");
  await page.waitForSelector("#accessMessage:text('does not match')");
  await fill("accessKey",url+"#key="+key+"&code=234567");
  await click("accessSubmit");
  await visible("stop");
  await page.goto(url+"?qr#key="+key+"&code=234567");
  await visible("stop");
  assert.equal(await saved(),"234567");
  assert.deepEqual(errors,[]);
  await page.close();
  console.log("Live, lazy Preview, setup, PIN changes, reconnect, forget and QR passed");
}

async function desktop(browser) {
  // Too low for the open card: it starts collapsed
  const low = await browser.newPage({viewport:{width:1280,height:720}});
  await low.goto(url+"#key="+key+"&code=234567");
  await low.waitForSelector("#stop:visible");
  await low.waitForSelector("#res:visible");
  await low.locator("#torqueSeg [data-v=on]").click();
  await low.waitForTimeout(100);
  assert.equal(await low.getAttribute("#resHead","aria-expanded"),"false");
  await low.close();
  const page = await browser.newPage({viewport:{width:1440,height:960}});
  page.setDefaultTimeout(5000);
  const errors = [];
  page.on("pageerror", e => { errors.push(e); console.error(e); });
  const bundle = process.argv[2] !== "--fixed-code" && process.argv[2];
  if (bundle) await page.route(url, route => route.fulfill({path:resolve(bundle),contentType:"text/html"}));
  await page.goto(url+"#key="+key+"&code=234567");
  await page.waitForSelector("#stop:visible");
  await page.waitForSelector("#res:visible");
  await page.waitForSelector("#torqueSeg [data-v=on][aria-pressed=true]");
  // Open by default on a tall screen, in the right column below the sliders
  await page.waitForSelector("#profiles:visible");
  const box = id => page.locator("#"+id).boundingBox();
  const [res, faders, actions, visual] = await Promise.all(["res","faders","toggle","assembly"].map(box));
  assert(res.y >= faders.y + faders.height - 1 && res.y + res.height <= actions.y + 1, JSON.stringify({res, faders, actions}));
  assert(res.x > visual.x + visual.width);
  assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
  // Start, Stop and the footer stay in view
  assert(await page.evaluate(() => document.getElementById("screen").scrollHeight <= document.getElementById("screen").clientHeight + 1));
  if (process.env.SHOTS) await page.screenshot({path: resolve(process.env.SHOTS, "live-desktop.png")});
  await page.locator("#resistance").click();
  await page.waitForSelector("#resistancePanel:visible");
  if (process.env.SHOTS) await page.screenshot({path: resolve(process.env.SHOTS, "advanced-desktop.png")});
  await page.locator("#close").click();
  await page.locator("#torqueSeg [data-v=off]").click();
  await page.waitForTimeout(900);
  assert.equal(await page.getAttribute("#torqueSeg [data-v=off]","aria-pressed"),"true");
  assert.deepEqual(errors,[]);
  await page.close();
  console.log("Desktop layout of the resistance card passed");
}

async function safety(browser) {
  const open = async (hash) => {
    const page = await browser.newPage({viewport:{width:360,height:640},hasTouch:true,isMobile:true});
    page.setDefaultTimeout(5000);
    page.errors = [];
    page.on("pageerror", e => { page.errors.push(e); console.error(e); });
    const bundle = process.argv[2] !== "--fixed-code" && process.argv[2];
    if (bundle) await page.route(url, route => route.fulfill({path:resolve(bundle),contentType:"text/html"}));
    await page.goto(url+hash);
    return page;
  };
  const slide = (page, id, value) => page.locator("#"+id).evaluate((el,v)=>{
    el.value=v; el.dispatchEvent(new Event("input"));
  },value);
  const owner = await open("#key="+key+"&code=234567");
  await owner.waitForSelector("#stop:visible");
  await owner.locator("#options").tap();
  assert.equal(await owner.getAttribute('#unitSeg [data-v="abs"]', 'aria-pressed'), 'true');
  await owner.locator('#unitSeg [data-v="rel"]').tap();
  await owner.locator("#safetyOption").tap();
  await owner.waitForSelector("#safetyPanel:visible");
  assert.equal(await owner.textContent("#heading"),"Safety limits");
  assert.equal(await owner.textContent("#l_depthVal"),"100%");
  assert(await owner.isDisabled("#safetySave"));
  // Lowering works while the machine runs
  await owner.locator("#sheet").evaluate(el=>el.close());
  await owner.selectOption("#pattern",{label:"Simple Stroke"});
  await owner.locator("#toggle").tap();
  await owner.waitForSelector("#state:text('Moving')");
  await owner.locator("#options").tap();
  await owner.locator("#safetyOption").tap();
  await slide(owner,"l_depth",60);
  await slide(owner,"l_speed",50);
  assert.equal(await owner.textContent("#l_depthVal"),"60%");
  await owner.locator("#safetySave").tap();
  await owner.waitForSelector("#safetyMessage:text('Saved')");
  // Raising does not, until it stops
  await slide(owner,"l_depth",80);
  await owner.locator("#safetySave").tap();
  await owner.waitForSelector("#safetyMessage:text('Stop the machine')");
  await owner.locator("#close").tap();
  assert.equal(await owner.getAttribute("#depth","max"),"60");
  assert.equal(await owner.getAttribute("#speed","max"),"50");
  assert.match(await owner.textContent("#depthVal"),/max. 60%/);
  assert(Number(await owner.inputValue("#depth")) <= 60);
  // Trying to go above a limit: the first time why not, then keep or raise it
  await slide(owner,"depth",60);
  await owner.focus("#depth");
  await owner.keyboard.press("ArrowRight");
  await owner.waitForSelector("#limitAsk:visible");
  assert.equal(await owner.textContent("#limitTitle"),"Depth limit: 60%");
  assert(await owner.isHidden("#limitKeys"));
  await owner.keyboard.press("ArrowRight");
  await owner.waitForSelector("#limitRaise:visible");
  assert.equal(await owner.textContent("#limitRaise"),"Raise to 70%");
  // Not while it moves, and STOP stays within reach
  assert(await owner.isDisabled("#limitRaise"));
  assert.match(await owner.textContent("#limitText"),/Stop the machine first/);
  const boxes = await owner.evaluate(() => ["limitAsk","stop"].map(id => document.getElementById(id).getBoundingClientRect()).map(r => [r.top,r.bottom]));
  assert(boxes[0][1] < boxes[1][0]);
  if (process.env.SHOTS) await owner.screenshot({path: resolve(process.env.SHOTS, "limit-moving-360.png")});
  await owner.locator("#limitKeep").tap();
  assert(await owner.isHidden("#limitAsk"));
  assert.equal(await owner.getAttribute("#depth","max"),"60");
  // With a finger: dragged past the end of the slider, twice
  const past = async id => {
    const r = await owner.locator("#"+id).boundingBox(), y = r.y+r.height/2;
    await owner.mouse.move(r.x+r.width*0.7,y); await owner.mouse.down();
    await owner.mouse.move(r.x+r.width+6,y,{steps:4}); await owner.mouse.up();
  };
  await slide(owner,"speed",20);
  await past("speed");
  assert.equal(await owner.textContent("#limitTitle"),"Speed limit: 50%");
  assert(await owner.isHidden("#limitKeys"));
  await past("speed");
  assert(await owner.isVisible("#limitRaise"));
  // Only reaching it, or a slider without a limit: nothing
  await owner.locator("#limitKeep").tap();
  await owner.focus("#stroke");
  await slide(owner,"stroke",100);
  await owner.keyboard.press("ArrowRight");
  assert(await owner.isHidden("#limitAsk"));
  // A second phone without the PIN can stop it
  const viewer = await open("#key="+key);
  await viewer.waitForSelector("#conn.on");
  await viewer.waitForSelector("#stop:visible");
  assert(await viewer.isHidden("#toggle"));
  await viewer.locator("#stop").tap();
  await owner.waitForSelector("#state:text('Stopped')");
  await viewer.waitForSelector("#stop",{state:"hidden"});
  assert.deepEqual(viewer.errors,[]);
  await viewer.close();
  // Stopped: it can be raised where it was in the way
  await slide(owner,"depth",60);
  await owner.focus("#depth");
  await owner.keyboard.press("ArrowRight");
  await owner.keyboard.press("ArrowRight");
  await owner.waitForSelector("#limitRaise:not([disabled])");
  if (process.env.SHOTS) await owner.screenshot({path: resolve(process.env.SHOTS, "limit-360.png")});
  await owner.locator("#limitRaise").tap();
  await owner.waitForSelector("#limitAsk",{state:"hidden"});
  await owner.waitForSelector("#depth[max='70']");
  assert.equal(await owner.inputValue("#depth"),"60");
  // Its name: everyone sees it, and empty is the usual one
  await owner.locator("#options").tap();
  await owner.locator("#nameOption").tap();
  assert.equal(await owner.inputValue("#ownName"),"");
  assert(await owner.isDisabled("#nameSave"));
  await owner.fill("#ownName","Café");
  assert(await owner.isDisabled("#nameSave"));
  assert.match(await owner.textContent("#nameHint"),/without accents/);
  await owner.fill("#ownName","Bedroom upstairs 123");
  await owner.locator("#nameSave").tap();
  await owner.waitForSelector("#nameMessage:text('Saved')");
  await owner.waitForSelector("#deviceName:text('Bedroom upstairs 123')",{state:"attached"});
  if (process.env.SHOTS) await owner.screenshot({path: resolve(process.env.SHOTS, "name-360.png")});
  await owner.locator("#close").tap();
  // The longest name leaves the rest of the bar alone
  const bar = await owner.evaluate(() => { const r = document.getElementById("options").getBoundingClientRect(); return [r.right, innerWidth]; });
  assert(bar[0] <= bar[1], bar.join());
  if (process.env.SHOTS) await owner.screenshot({path: resolve(process.env.SHOTS, "name-bar-360.png")});
  await owner.locator("#options").tap();
  await owner.locator("#nameOption").tap();
  assert.equal(await owner.inputValue("#ownName"),"Bedroom upstairs 123");
  await owner.fill("#ownName","");
  await owner.locator("#nameSave").tap();
  await owner.waitForSelector("#deviceName:text('OSSM 42AB')",{state:"attached"});
  await owner.locator("#close").tap();
  // Stopped: raising works, back to no limits for the other tests
  await owner.locator("#options").tap();
  await owner.locator("#safetyOption").tap();
  for (const k of ["speed","depth","stroke","acceleration"]) await slide(owner,"l_"+k,100);
  await owner.locator("#safetySave").tap();
  await owner.waitForSelector("#safetyMessage:text('Saved')");
  await owner.locator("#close").tap();
  assert.equal(await owner.getAttribute("#depth","max"),"100");
  await owner.locator("#options").tap();
  await owner.locator("#safetyOption").tap();
  if (process.env.SHOTS) await owner.screenshot({path: resolve(process.env.SHOTS, "safety-360.png")});
  await owner.locator("#close").tap();
  // Presets: save what runs, load it back, clear it
  await owner.waitForSelector("#presets:visible");
  await owner.selectOption("#pattern",{label:"Knot"});
  await slide(owner,"depth",70);
  await owner.waitForTimeout(700);
  await owner.locator("#presets").tap();
  await owner.waitForSelector("#presetsPanel:visible");
  assert.equal(await owner.textContent("#presetList .preset:nth-child(2) b"),"2 · Empty");
  await owner.locator("[aria-label='Save preset 2']").tap();
  await owner.waitForSelector("#presetMessage:text('Saved')");
  await owner.waitForSelector("#presetList .preset:nth-child(2) b:text('2 · Knot')");
  assert.match(await owner.textContent("#presetList .preset:nth-child(2) small"),/Depth 70%/);
  await owner.locator("#close").tap();
  await owner.selectOption("#pattern",{label:"Simple Stroke"});
  await slide(owner,"depth",30);
  await owner.waitForTimeout(700);
  assert.equal(await owner.inputValue("#depth"),"30");
  await owner.locator("#presets").tap();
  await owner.locator("[aria-label='Load preset 2']").tap();
  await owner.waitForSelector("#presetMessage:text('Press Start')");
  await owner.locator("#close").tap();
  await owner.waitForTimeout(900);
  assert.equal(await owner.inputValue("#depth"),"70");
  assert.equal(await owner.textContent("#patternName"),"Knot");
  assert.equal(await owner.textContent("#state"),"Stopped");
  await owner.locator("#presets").tap();
  owner.once("dialog", dialog => dialog.accept());
  await owner.locator("[aria-label='Clear preset 2']").tap();
  await owner.waitForSelector("#presetList .preset:nth-child(2) b:text('2 · Empty')");
  await owner.waitForSelector("#presetMessage:text('Cleared')");
  if (process.env.SHOTS) await owner.screenshot({path: resolve(process.env.SHOTS, "presets-360.png")});
  await owner.locator("#close").tap();
  assert(await owner.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
  assert.deepEqual(owner.errors,[]);
  await owner.close();
  console.log("Safety limits, stop without control and presets passed");
}

// machineView of viewer.js with the examples all projects share (docs/device-link)
function derivation() {
  const source = readFileSync("ossm/crates/web-telemetry/assets/viewer.js","utf8")
    .match(/\/\/ <machine-view>\n([\s\S]*?)\/\/ <\/machine-view>/)[1];
  const machineView = new Function(source+"; return machineView;")();
  const {cases} = JSON.parse(readFileSync("docs/device-link/messages.json","utf8"));
  const T = 1_000_000;
  const link = messages => messages.reduce((l,m) => ({...l,[m.type]:m,at:{...l.at,[m.type]:T}}),{at:{}});
  const unknown = {state:"unknown",operator:"free",you:false,fault:null,moving:false};
  for (const {name, messages, expected} of cases) {
    const older = !messages[0].features, l = link(messages);
    // The examples are written for OSSM Streaming Tools; with older firmware "you" is this client
    const own = older && expected.operator === "ost" ? {...expected,operator:"viewer"} : expected;
    assert.deepEqual(machineView(l,T),own,name);
    assert.deepEqual(machineView(l,T+3000),own,name+", 3 s old");
    assert.deepEqual(machineView(l,T+3001),unknown,name+", too old");
    assert.deepEqual(machineView(l,T-1),unknown,name+", clock set back");
  }
  const messages = name => cases.find(c => c.name === name).messages;
  // Each of the two messages of older firmware can go missing
  for (const type of ["status","state"]) {
    const l = link(messages("older firmware: ready"));
    l.at[type] -= 3001;
    assert.deepEqual(machineView(l,T),unknown,type);
  }
  // Fresh status and state do not make up for a missing machine message
  const l = link(messages("machine wins over status"));
  l.at.machine -= 3001;
  assert.deepEqual(machineView(l,T),unknown);
  assert.deepEqual(machineView(link([messages("ready")[0],...messages("older firmware: ready").slice(1)]),T),unknown);
  const [hello, machine] = messages("ready");
  assert.deepEqual(machineView(link([hello,{...machine,state:"dancing"}]),T),unknown);
  assert.deepEqual(machineView({at:{}},T),unknown);
  console.log("Machine state and operator: "+cases.length+" shared examples passed");
}

// Connection, machine and operator apart; stale status; reconnect; older firmware
async function deviceLink(browser) {
  const mock = async options => (await fetch(url+"mock"+(options ? "?"+options : ""))).json();
  const open = async (hash, size = {width:360,height:640}) => {
    const page = await browser.newPage({viewport:size,hasTouch:true,isMobile:true});
    page.setDefaultTimeout(6000);
    page.errors = [];
    page.on("pageerror", e => { page.errors.push(e); console.error(e); });
    const bundle = process.argv[2] !== "--fixed-code" && process.argv[2];
    if (bundle) await page.route(url, route => route.fulfill({path:resolve(bundle),contentType:"text/html"}));
    await page.goto(url+hash);
    return page;
  };
  const text = (page, id) => page.textContent("#"+id);
  const shows = (page, id, value) => page.waitForFunction(([id,value]) =>
    document.getElementById(id).textContent === value && document.getElementById(id).checkVisibility(),[id,value]);
  const slide = (page, id, value) => page.locator("#"+id).evaluate((el,v)=>{
    el.value=v; el.dispatchEvent(new Event("input"));
  },value);
  const shot = (page, name) => process.env.SHOTS && page.screenshot({path:resolve(process.env.SHOTS,name+".png")});
  // Nothing clipped, and no two parts of the top bar and the graph title on top of each other
  const fits = page => page.evaluate(() => {
    const seen = [];
    for (const id of ["deviceName","conn","operatorName","theme","options","state","chip","period","graphs"]) {
      const el = document.getElementById(id);
      if (!el.checkVisibility()) continue;
      const b = el.getBoundingClientRect();
      if (el.scrollWidth > el.clientWidth + 1 && getComputedStyle(el).display !== "inline") return id+" is clipped";
      if (b.left < 0 || b.right > innerWidth) return id+" is off screen";
      for (const o of seen) if (b.left < o.b.right-.5 && o.b.left < b.right-.5 && b.top < o.b.bottom-.5 && o.b.top < b.bottom-.5) return id+" overlaps "+o.id;
      seen.push({id,b});
    }
    return document.documentElement.scrollWidth <= innerWidth ? "" : "scrolls sideways";
  });

  await mock("remote=stop");
  const owner = await open("#key="+key+"&code=234567"), watcher = await open("#key="+key);
  // Three things apart, and which machine it is
  await shows(owner,"conn","Connected");
  await shows(owner,"deviceName","OSSM 42AB");
  await shows(owner,"state","Stopped");
  await shows(owner,"operatorName","You");
  // The other page sees a viewer: this one said what it is
  await shows(watcher,"operatorName","Another viewer");
  assert.deepEqual((await mock()).filter(m => m.type === "auth").at(-1),{type:"auth",client:"viewer",take:false});
  await owner.selectOption("#pattern",{label:"Simple Stroke"});
  await owner.locator("#toggle").tap();
  await shows(owner,"state","Calibrating…");
  await shows(owner,"state","Moving");
  // Paused only once the rod stands still
  await owner.evaluate(() => { window.states = []; new MutationObserver(() => window.states.push(document.getElementById("state").textContent))
    .observe(document.getElementById("state"),{childList:true}); });
  await owner.locator("#toggle").tap();
  await shows(owner,"state","Paused");
  assert.deepEqual(await owner.evaluate(() => window.states),["Stopping…","Paused"]);
  // An M5 remote takes over
  await mock("remote=play");
  for (const page of [owner,watcher]) { await shows(page,"state","Moving"); await shows(page,"operatorName","M5 remote"); }
  // That page has no control any more, and can still stop
  await owner.waitForSelector("#ctrlBtn:text('Take over')");
  assert(await owner.isHidden("#toggle"));
  assert(await owner.isDisabled("#depth"));
  assert(await owner.locator("#stop").isVisible());
  assert.equal(await fits(owner),"");
  await shot(owner,"taken-360");
  // Not back by itself
  await owner.waitForTimeout(2500);
  await shows(owner,"operatorName","M5 remote");
  // Taking over needs a yes and no PIN; the machine pauses and waits
  await owner.locator("#ctrlBtn").tap();
  assert.match(await text(owner,"accessNote"),/^M5 remote is in control\. If you take over, the OSSM pauses first/);
  assert(await owner.isHidden("#pin"));
  assert.match(await text(owner,"accessNote"),/This browser then takes control/);
  await shot(owner,"take-over-360");
  const authCount = (await mock()).filter(m => m.type === "auth").length;
  await owner.locator("#keepWatching").tap();
  assert(await owner.isHidden("#sheet"));
  await shows(owner,"operatorName","M5 remote");
  await shows(owner,"state","Moving");
  assert.equal((await mock()).filter(m => m.type === "auth").length,authCount);
  await owner.locator("#ctrlBtn").tap();
  await owner.locator("#accessSubmit").tap();
  await shows(owner,"operatorName","You");
  await shows(owner,"state","Paused");
  assert.deepEqual((await mock()).filter(m => m.type === "auth").at(-1),{type:"auth",client:"viewer",take:true});
  await owner.waitForTimeout(700);
  await shows(owner,"state","Paused");
  assert(await owner.isHidden("#sheet"));
  // The other viewer never had control: the PIN first
  await watcher.locator("#ctrlBtn").tap();
  assert(await watcher.isHidden("#keepWatching"));
  await watcher.fill("#pin","234567");
  await watcher.locator("#accessSubmit").tap();
  await watcher.waitForSelector("#accessSubmit:text('Take over')");
  assert.match(await text(watcher,"accessNote"),/^Another viewer is in control/);
  await watcher.keyboard.press("Escape");
  await owner.locator("#toggle").tap();
  await shows(owner,"state","Moving");
  await owner.waitForSelector("#toggle:text('Pause')");
  assert.equal(await fits(owner),"");
  await shot(owner,"link-360");

  // No status for a while, with the connection open and motion still coming in
  await mock("stale=60");
  await owner.waitForTimeout(1500);
  assert.equal(await text(owner,"state"),"Moving");
  for (const page of [owner,watcher]) {
    await shows(page,"state","Status unknown");
    await shows(page,"operatorName","Unknown");
    assert.equal(await text(page,"conn"),"Connected");
    assert(await page.locator("#stop").isEnabled());
  }
  assert.equal(await text(owner,"toggle"),"Waiting…");
  for (const id of ["toggle","pattern","depth"]) assert(await owner.isDisabled("#"+id),id);
  assert.equal(await fits(owner),"");
  await shot(owner,"unknown-360");
  // Not even when something still gets to the handlers; Stop does get through
  let before = (await mock()).length;
  await owner.evaluate(() => {
    document.getElementById("toggle").onclick();
    for (const id of ["depth","speed"]) document.getElementById(id).dispatchEvent(new Event("input"));
    document.getElementById("pattern").dispatchEvent(new Event("change"));
  });
  await owner.waitForTimeout(300);
  assert.deepEqual((await mock()).slice(before),[]);
  await watcher.locator("#stop").tap();
  await watcher.waitForSelector("#actionHint:text('Motor off unconfirmed')");
  await watcher.waitForTimeout(300);
  assert.deepEqual((await mock()).slice(before),[{type:"stop"}]);
  assert.equal(await text(owner,"state"),"Status unknown");
  // The first status ends it, nothing starts
  await mock("stale=0");
  await shows(owner,"state","Stopped");
  assert.equal(await text(owner,"toggle"),"Start");
  assert.deepEqual((await mock()).slice(before),[{type:"stop"}]);

  await watcher.waitForFunction(() => !document.querySelector("#actionHint").textContent.includes("unconfirmed"));
  // When the previous state still looks ready, do not let an immediate tap restart the machine.
  await mock("stale=60");
  await owner.locator("#stop").tap();
  await owner.waitForSelector("#actionHint:text('Motor off unconfirmed')");
  assert(await owner.isDisabled("#toggle"));
  assert(await owner.isDisabled("#depth"));
  await owner.evaluate(() => document.getElementById("toggle").onclick());
  await mock("stale=0");
  await owner.waitForSelector("#toggle:enabled");
  assert.deepEqual((await mock()).slice(before),[{type:"stop"},{type:"stop"}]);

  // Nothing at all arrives, though the socket stays open
  await mock("silent=4.5");
  await shows(owner,"conn","No response");
  await shows(owner,"state","Status unknown");
  await shows(owner,"conn","Connected");
  await shows(owner,"state","Stopped");

  // The connection drops while playing, with a setting on its way
  await owner.locator("#toggle").tap();
  await shows(owner,"state","Moving");
  await shows(owner,"operatorName","You");
  await slide(owner,"depth",44);
  await owner.waitForTimeout(700);
  before = (await mock()).length;
  await owner.evaluate(() => {
    const seen = window.seen = [];
    const look = () => seen.push(["conn","state","toggle","depthVal","patternName"].map(id => document.getElementById(id).textContent)
      .concat(document.getElementById("operator").hidden));
    new MutationObserver(look).observe(document.getElementById("conn"),{childList:true});
  });
  const closed = owner.waitForFunction(() => document.getElementById("conn").textContent === "Reconnecting…");
  const settings = owner.evaluate(async () => {
    // Set right up to the moment the page notices
    while (document.getElementById("conn").textContent === "Connected") {
      window.last = Math.random() * 100 | 0;
      const el = document.getElementById("stroke");
      el.value = window.last; el.dispatchEvent(new Event("input"));
      await new Promise(done => setTimeout(done,5));
    }
  });
  await mock("drop=1");
  await closed; await settings;
  await shows(owner,"state","Status unknown");
  assert.equal(await text(owner,"depthVal"),"–");
  assert.equal(await text(owner,"patternName"),"–");
  assert(await owner.isHidden("#operator"));
  assert(await owner.isHidden("#toggle"));
  assert.equal(await fits(owner),"");
  await shot(owner,"reconnecting-360");
  const dropped = (await mock()).length;
  await shows(owner,"conn","Connected");
  await owner.waitForSelector("#toggle:text('Resume')");
  await shows(owner,"state","Paused");
  await owner.waitForTimeout(1500);
  // Control comes back, nothing else is sent: the machine still waits
  assert.deepEqual((await mock()).slice(dropped),[{type:"auth",client:"viewer",take:false}]);
  assert((await mock()).slice(before,dropped).every(m => m.type === "set"));
  assert.equal(await text(owner,"state"),"Paused");
  assert.match(await text(owner,"depthVal"),/^\d+ mm · 44%$/);

  // A drop during the guide's test strokes: closes it, without setting back what was before
  await owner.locator("#options").tap();
  await owner.locator("#tuningOption").tap();
  await owner.locator("#wizStart").tap();
  await owner.locator("#wizNext").tap();
  await owner.locator("#wizToggle").tap();
  await owner.waitForSelector("#wizToggle:text('Pause')");
  before = (await mock()).length;
  await mock("drop=1");
  await shows(owner,"conn","Reconnecting…");
  assert(await owner.isHidden("#sheet"));
  await shows(owner,"conn","Connected");
  await shows(owner,"state","Paused");
  await owner.waitForTimeout(500);
  assert.deepEqual((await mock()).slice(before),[{type:"auth",client:"viewer",take:false}]);

  // Faults: a failed calibration may be tried again, the others not
  await mock("fault=homing_failed");
  await shows(owner,"state","Calibration failed");
  assert(await owner.isEnabled("#toggle"));
  await mock("fault=tracking");
  await owner.waitForSelector("#state:text('Tracking fault')");
  await owner.waitForSelector("#toggle:disabled");
  assert(await owner.locator("#stop").isVisible());
  await mock("fault=none");
  await shows(owner,"state","Stopped");

  // Older firmware: the same from status and state
  await mock("old=1&drop=1");
  await shows(owner,"deviceName","OSSM");
  await shows(owner,"operatorName","You");
  await shows(watcher,"operatorName","Another app");
  await shows(owner,"state","Stopped");
  await owner.locator("#toggle").tap();
  await shows(owner,"state","Moving");
  await mock("stale=3.6");
  await shows(owner,"state","Status unknown");
  await shows(owner,"state","Moving");
  await owner.locator("#stop").tap();
  await shows(watcher,"state","Stopped");
  await mock("old=0&drop=1");
  await shows(owner,"deviceName","OSSM 42AB");

  // The longest words, with a Torque phase, also on a smaller phone and on a desktop
  await owner.waitForSelector("#toggle:enabled");
  await owner.locator("#torqueSeg [data-v=on]").tap();
  await mock("remote=play&as=ost");
  await shows(owner,"operatorName","OSSM Streaming Tools");
  for (const [width,height] of [[320,568],[360,640],[1280,800]]) {
    await owner.setViewportSize({width,height});
    await owner.evaluate(() => { document.getElementById("conn").textContent = "Reconnecting…"; });
    await owner.waitForSelector("#chip:visible");
    assert.equal(await fits(owner),"",width+" px");
    await shot(owner,"longest-"+width);
  }
  // OST let go: control needs neither a question nor the PIN
  await mock("remote=stop"); await mock("remote=gone");
  await owner.locator("#ctrlBtn").tap();
  await shows(owner,"operatorName","You");
  await owner.locator("#torqueSeg [data-v=off]").tap();
  for (const page of [owner,watcher]) { assert.deepEqual(page.errors,[]); await page.close(); }
  console.log("Device link: operator, stale status, reconnect, faults and older firmware passed");
}

async function setup(browser) {
  const page = await browser.newPage();
  page.setDefaultTimeout(5000);
  const file = pathToFileURL(resolve("ossm/crates/web-telemetry/assets/ossm-setup.html")).href;
  await page.addInitScript(key => {
    const bytes = text => new TextEncoder().encode(text);
    const port = {
      async open(){}, async close(){},
      readable: new ReadableStream({start(controller){
        for (const chunk of ["WebSocket access ", "key: "+key+"\nControl co","de: 123456\n"])
          controller.enqueue(bytes(chunk));
      }})
    };
    Object.defineProperty(navigator,"serial",{value:{requestPort:async()=>port}});
    const device = new EventTarget();
    device.gatt = {connect: async()=>({getPrimaryService:async()=>({
      getCharacteristic:async id=>({
        readValue:async()=>new DataView(bytes(id.includes("-4030-")?key:"123456").buffer),
        writeValueWithResponse:async data=>{window.wifi=[...data];}
      })
    })}),disconnect(){}};
    Object.defineProperty(navigator,"bluetooth",{value:{requestDevice:async()=>device}});
  }, key);
  for (const method of ["usb","ble"]) {
    await page.goto(file);
    await page.click("#"+method);
    await page.waitForSelector("#result:visible");
    assert.equal(await page.textContent("#pin"),"123456");
    if (method === "ble") {
      await page.click("#wifi summary");
      await page.fill("#ssid","Tést");
      await page.fill("#password","pass1234");
      await page.click("#network button");
      assert.deepEqual(await page.evaluate(()=>window.wifi),[1,1,5,...Buffer.from("Tést"),8,...Buffer.from("pass1234")]);
    }
    await page.route("http://ossm.local/**",route=>route.fulfill({contentType:"text/html",body:"mock"}));
    await page.click("#go");
    await page.waitForURL("http://ossm.local/#key="+key+"&code=123456&setup=1");
  }
  console.log("USB boot log, Bluetooth pairing, Wi-Fi payload and setup link passed with mock devices");
}
(async () => {
  const fixed = process.argv.includes("--fixed-code");
  derivation();
  const mock = spawn("python3",["-u","scripts/telemetry-mock.py","--port","18796","--key",key,...(fixed?["--fixed-code"]:[])],
    {stdio:["ignore","pipe","inherit"]});
  let browser;
  try {
    await Promise.race([once(mock.stdout,"data"),once(mock,"exit").then(()=>{throw Error("Mock failed to start");})]);
    browser = await chromium.launch();
    await live(browser, fixed);
    if (!fixed) await desktop(browser);
    if (!fixed) await safety(browser);
    if (!fixed) await deviceLink(browser);
    if (!fixed) await setup(browser);
  } finally { mock.kill(); await browser?.close(); }
})().catch(err=>{console.error(err); process.exitCode=1;});

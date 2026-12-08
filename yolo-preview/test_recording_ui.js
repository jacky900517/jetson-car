// Run with: node yolo-preview/test_recording_ui.js
// Exercises the actual page script with a small DOM and controlled HTTP responses.
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");
const { webcrypto } = require("node:crypto");

const html = fs.readFileSync(path.join(__dirname, "index.html"), "utf8");
const script = html.split("<script>")[1].split("</script>")[0];
const startup = "controls();refreshRecordings(true);poll();";
assert(script.includes(startup), "Test must suppress only page startup");

function element() {
  return {
    textContent: "", value: "", disabled: false, hidden: false, dataset: {},
    children: [], replacements: 0, attributes: {}, style: {}, checked: false,
    append(...items) { this.children.push(...items); },
    replaceChildren(...items) { this.children = items; this.replacements++; },
    setAttribute(name, value) { this.attributes[name] = String(value); },
    removeAttribute(name) { delete this.attributes[name]; },
    hasAttribute(name) { return Object.hasOwn(this.attributes, name); },
  };
}

function harness() {
  const elements = new Map([...html.matchAll(/id="([^"]+)"/g)].map(m => [m[1], element()]));
  // SVGElement.hidden is not an attribute-reflecting property. Reproduce the
  // real initial markup, so a mistaken .hidden=false cannot unhide the overlay.
  const overlay = elements.get("steeringOverlay");
  delete overlay.hidden;
  overlay.setAttribute("hidden", "");
  const listeners = {}, intervals = [];
  const context = {
    crypto: webcrypto, Uint8Array,
    window: { addEventListener(name, handler) { listeners[name] = handler; } },
    document: {
      getElementById(id) {
        assert(elements.has(id), "Unknown element: " + id);
        return elements.get(id);
      },
      hidden: false, addEventListener(name, handler) { listeners[name] = handler; },
      activeElement: null, createElement: element, createDocumentFragment: element,
    },
    location: { href: "http://100.101.163.127:8082/", origin: "http://100.101.163.127:8082" },
    URL, Date, Number, String, Math, Array, JSON, Error, AbortSignal, AbortController,
    setInterval(callback, ms) { intervals.push({callback, ms}); }, setTimeout() {}, clearTimeout() {},
    fetch() { throw Error("Unexpected HTTP request"); },
  };
  vm.createContext(context);
  const run = source => vm.runInContext(source, context);
  run(script.replace(startup, ""));
  run("listBusy=true"); // Separate tests explicitly exercise list refresh.
  return { context, elements, run, listeners, intervals };
}

function status(recordState = "idle") {
  return {
    state: "running", confidence: .25, age_ms: 10, model: "YOLO",
    focus: {available:true, auto:true, position:290, minimum:0, maximum:1023, step:1},
    metrics: {
      fps: 10, inference_ms: 18, count: 1, width: 640, height: 640,
      source_width: 1280, source_height: 720, processing_ms: 100, confidence: .25,
    },
    drive: {link:"connected", active:false, can_start:true, run_id:0, stop_epoch:3, message:"車道已就緒", vehicle:{state:2,state_name:"已就緒"},last_stop:null, config:{pwm:40,invert_steering:false},commanded:{pwm:0,turn:0}},
    recording: { state: recordState, elapsed: 65, frames: 100, dropped: 2, width: 640, height: 640 },
  };
}
const response = data => ({ ok: true, json: async () => data });
function deferred() {
  let resolve;
  const promise = new Promise(done => { resolve = done; });
  return { promise, resolve };
}

async function main() {
  {
    const { context, elements: e, run } = harness();
    for (const [reason, message] of [
      ["max_duration", "10 分鐘上限"],
      ["low_disk", "磁碟空間不足"],
      ["camera_stale", "3 秒未取得"],
      ["camera_error", "相機發生錯誤"],
      ["camera_stopped", "相機已停止"],
    ]) {
      for (const state of ["processing", "idle"]) {
        context.s = status(state);
        context.s.recording.reason = reason;
        run("applyStatus(s)");
        assert(e.get("recordMessage").textContent.includes(message), state + " should explain " + reason);
        assert(e.get("recordMessage").textContent.includes(state === "idle" ? "已儲存" : "正在轉換"));
      }
    }
    run("disconnected()");
    assert.equal(e.get("recordState").textContent, "錄影狀態未知");
    assert(e.get("recordMessage").textContent.includes("可能仍在進行"));
    assert(!e.get("recordMessage").textContent.includes("已儲存"), "Unconfirmed status must not repeat saved state");
  }
  {
    const { context, elements: e, run } = harness();
    context.s = status();
    run("applyStatus(s)");
    assert.equal(e.get("recordStart").disabled, false);
    assert.equal(e.get("recordStop").disabled, true);
    context.s.recording.state = "recording";
    run("applyStatus(s)");
    assert.equal(e.get("recordStart").disabled, true);
    assert.equal(e.get("recordStop").disabled, false);
    assert.equal(e.get("recordElapsed").textContent, "01:05");
    assert.equal(e.get("recordSize").textContent, "640 × 640");
    run("disconnected()");
    assert.equal(e.get("recordState").textContent, "錄影狀態未知");
    assert.equal(e.get("recordFrames").textContent, "100");
    assert.equal(e.get("recordStart").disabled, true);
    assert.equal(e.get("recordStop").disabled, true);
    context.s.recording.state = "processing";
    run("applyStatus(s)");
    assert.equal(e.get("recordState").textContent, "正在儲存 MP4");
    assert.equal(e.get("recordStart").disabled, true);
    assert.equal(e.get("recordStop").disabled, true);
    context.s.recording.state = "idle";
    context.s.age_ms = 2200;
    run("applyStatus(s)");
    assert.equal(e.get("recordStart").disabled, true, "Stale camera cannot begin recording");
    run('hide("相機已停止")');
    assert(e.get("detail").textContent.includes("YOLO26n-seg"), "Stopped view must identify the trained model");
    assert(!e.get("detail").textContent.includes("YOLOE"));
    assert.equal(e.get("frame").hidden, true);
  }
  {
    const { context, elements: e, run } = harness();
    context.s = status();
    run("applyStatus(s)");
    for (const [endpoint, before, after] of [
      ["/api/record/start", "idle", "recording"],
      ["/api/record/stop", "recording", "processing"],
    ]) {
      const oldPoll = deferred(), command = deferred(), calls = [];
      context.fetch = (url) => {
        calls.push(url);
        if (url === "/api/status") return oldPoll.promise;
        if (url === endpoint) return command.promise;
        throw Error("Unexpected request: " + url);
      };
      const polling = run("poll()");
      const action = run(`action(${JSON.stringify(endpoint)})`);
      assert.equal(e.get("recordStart").disabled, true);
      assert.equal(e.get("recordStop").disabled, true);
      await run('action("/api/record/start")');
      assert.equal(calls.length, 2, "Only one command may be pending");
      command.resolve(response(status(after)));
      await action;
      const confirmedLabel = e.get("recordState").textContent;
      oldPoll.resolve(response(status(before)));
      await polling;
      assert.equal(e.get("recordState").textContent, confirmedLabel, "Late status must not undo the confirmed command");
      assert.equal(run("lastStatus.recording.state"), after);
    }
  }
  {
    const { context, elements: e, run } = harness();
    context.fetch = async url => {
      if (url === "/api/status") return response(status("recording"));
      throw Error("Image transfer failed");
    };
    await run("poll()");
    assert.equal(e.get("recordState").textContent, "● 錄影中", "Image failure must not change recorder state");
    assert.equal(e.get("recordStop").disabled, false);
    context.fetch = async () => { throw Error("Offline"); };
    await run("poll()");
    assert.equal(e.get("recordState").textContent, "錄影狀態未知", "Offline must not claim recording stopped");
    assert.equal(e.get("recordFrames").textContent, "100");
  }
  {
    const { context, elements: e, run } = harness();
    context.s = status();
    run("applyStatus(s)");
    context.fetch = async () => ({ ok: false, json: async () => ({ error: "磁碟空間不足" }) });
    await run('action("/api/record/start")');
    assert.equal(e.get("error").textContent, "磁碟空間不足");
    assert.equal(run("statusKnown"), true, "A server rejection is not a disconnected server");
    assert.equal(run('downloadLink("https://example.org/x.mp4","x")'), null);
    assert.equal(run('downloadLink(undefined,"x")'), null);
    assert.equal(run('downloadLink("/recordings/one.mp4","下載 MP4").href'), "http://100.101.163.127:8082/recordings/one.mp4");
    const name = '<img src=x onerror="alert(1)">';
    const items = [{ name, bytes: 1024, duration: 12, width: 1280, height: 720, frames: 120,
      created: "2026-10-20T08:00:00Z", url: "/recordings/one.mp4", metadata_url: "/recordings/one.json" }];
    context.fetch = async () => response({ recordings: items });
    run("listBusy=false");
    await run("refreshRecordings(true)");
    await run("refreshRecordings(true)");
    assert.equal(e.get("recordList").replacements, 1, "Unchanged list should not redraw");
    const item = e.get("recordList").children[0].children[0];
    assert.equal(item.children[0].children[0].textContent, name, "Filename is text, never HTML");
    assert.equal(item.children[1].children.length, 2);
  }
  {
    const {context, elements:e, run}=harness();
    context.s=status();run("applyStatus(s)");
    assert.equal(e.get("focusState").textContent,"自動對焦中");
    assert.equal(e.get("focusApply").disabled,false);
    e.get("focusPosition").value="360";run('$("focusPosition").oninput()');
    run("applyStatus(s)");assert.equal(e.get("focusPosition").value,"360","Polling preserves an unapplied focus choice");
    let submitted;
    context.fetch=async(url,options)=>{submitted={url,body:JSON.parse(options.body)};const s=status();s.focus.auto=false;s.focus.position=360;return response(s);};
    await run('$("focusApply").onclick()');
    assert.deepEqual(submitted,{url:"/api/focus",body:{mode:"manual",position:360}});
    assert.equal(e.get("focusState").textContent,"對焦已固定");
    run("disconnected()");assert.equal(e.get("focusApply").disabled,true);
  }
  {
    const {context, elements:e, run}=harness();
    context.s=status();run("applyStatus(s)");
    assert.equal(e.get("driveStart").disabled,false);
    assert.equal(run("ownsDrive"),false,"Loading the page never acquires a drive session");
    context.s.drive.active=true;context.s.drive.run_id=12;run("applyStatus(s)");
    const calls=[];context.fetch=async url=>{calls.push(url);return response(context.s);};
    await run("driveHeartbeat()");
    assert.deepEqual(calls,[],"Another tab's running vehicle never receives this tab's heartbeat");
    assert.equal(e.get("driveStart").disabled,true);
    assert(e.get("driveState").textContent.includes("其他頁面"));
    for(const mutate of [s=>{s.age_ms=301;},s=>{s.state="stale";},s=>{s.drive.can_start=false;}]){
      context.s=status();mutate(context.s);run("applyStatus(s)");
      assert.equal(e.get("driveStart").disabled,true,"Stale or rejected guidance cannot start a vehicle");
      await run('driveAction("/api/drive/start")');
      assert.deepEqual(calls,[]);
    }
    context.s=status();run("applyStatus(s);lastOK=Date.now()-350;driveControls()");
    assert.equal(e.get("driveStart").disabled,true,"A previously fresh status ages out between polls");
    run("disconnected()");
    assert.equal(e.get("driveStop").disabled,false,"Emergency stop remains accessible without status");
    assert(html.includes("UART 失聯、控制迴圈停頓與車端硬體故障仍會停車"));
  }
  {
    const {context, elements:e, run, listeners}=harness();
    context.s=status();run("applyStatus(s)");
    const calls=[];
    context.fetch=async(url,options)=>{
      const body=JSON.parse(options.body);calls.push({url,body});
      const s=status();s.drive.active=url!=="/api/drive/stop";s.drive.run_id=11;
      if(url==="/api/drive/start")s.drive.owner_confirmed=true;
      return response(s);
    };
    await run('driveAction("/api/drive/start")');
    assert.equal(run("ownsDrive"),true);assert.equal(run("ownedRunId"),11);
    assert.equal(calls[0].body.stop_epoch,3);
    assert.match(calls[0].body.owner,/^[a-f0-9]{48}$/);
    assert.equal(e.get("focusAuto").disabled,true,"Changing vision settings is disabled during autonomous drive");
    await run("driveHeartbeat()");
    assert.equal(calls[1].url,"/api/drive/heartbeat");assert.equal(calls[1].body.owner,calls[0].body.owner);
    context.s=status();context.s.drive.active=true;context.s.drive.run_id=12;run("applyStatus(s)");
    assert.equal(run("ownsDrive"),false,"A changed run ID revokes this tab's ownership");
    await run("driveHeartbeat()");assert.equal(calls.length,2);
    context.s=status();run("applyStatus(s)");await run('driveAction("/api/drive/start")');
    context.document.hidden=true;listeners.visibilitychange();
    assert.equal(run("ownsDrive"),false);assert.equal(calls.at(-1).url,"/api/drive/stop");
    await new Promise(resolve=>setImmediate(resolve));
    assert.equal(e.get("driveStart").disabled,true,"Hidden tabs cannot restart");
  }
  {
    const {context,elements:e,run}=harness();context.s=status();run("applyStatus(s)");
    const start=deferred(),stop=deferred(),calls=[];
    context.fetch=(url,options)=>{calls.push({url,body:JSON.parse(options.body)});return url==="/api/drive/start"?start.promise:stop.promise;};
    const starting=run('driveAction("/api/drive/start")');
    assert.equal(e.get("driveStop").disabled,false,"Emergency stop bypasses a pending start");
    const stopping=run("haltDrive()");
    assert.equal(calls.length,2,"Stop is dispatched immediately, without waiting for start");
    assert.equal(calls[1].url,"/api/drive/stop");
    const stopped=status();stopped.drive.stop_epoch=4;stop.resolve(response(stopped));await stopping;
    const late=status();late.drive.active=true;late.drive.run_id=1;late.drive.owner_confirmed=true;start.resolve(response(late));await starting;
    assert.equal(run("ownsDrive"),false);assert.equal(run("lastStatus.drive.active"),false,"Late start response cannot undo stop");
    await run("driveHeartbeat()");assert.equal(calls.length,2);
    const command=deferred();context.fetch=(url)=>url==="/api/focus"?command.promise:Promise.resolve(response(stopped));
    const focus=run('action("/api/focus",{mode:"auto"})');
    await run("haltDrive()");
    command.resolve(response(late));await focus;
    assert.equal(run("lastStatus.drive.active"),false,"A late unrelated command cannot restore the pre-stop status");
  }
  {
    const {context,run,listeners}=harness();context.s=status();run("applyStatus(s)");
    const calls=[];let failHeartbeat=false;
    context.fetch=async(url,options)=>{
      calls.push({url,options});if(url==="/api/drive/heartbeat"&&failHeartbeat)throw Error("Offline");
      const s=status();s.drive.active=url!=="/api/drive/stop";s.drive.run_id=4;s.drive.owner_confirmed=url==="/api/drive/start";
      return response(s);
    };
    await run('driveAction("/api/drive/start")');failHeartbeat=true;await run("driveHeartbeat()");
    assert.equal(run("ownsDrive"),false);assert.equal(calls.at(-1).url,"/api/drive/stop","Failed heartbeats trigger best-effort stop");
    await new Promise(resolve=>setImmediate(resolve));
    failHeartbeat=false;context.s=status();run("applyStatus(s)");await run('driveAction("/api/drive/start")');
    listeners.pagehide();assert.equal(calls.at(-1).url,"/api/drive/stop");assert.equal(calls.at(-1).options.keepalive,true);
    assert.equal(run("ownsDrive"),false);
  }
  {
    const {context,elements:e,run,intervals}=harness();
    const svg=e.get("steeringOverlay");
    svg.hidden=false;
    assert.equal(svg.hasAttribute("hidden"),true,"SVG hidden expando must not change the hidden attribute in this DOM mock");
    context.meta={seq:21,width:1600,height:640,age_ms:15,guidance:{state:"both",confidence:80,direction:"right",path:[[800,620],[850,420],[930,200]],target:[850,420],observed_y:[200,620],control_eligible:true}};
    run("drawGuidance(meta)");
    assert.equal(e.get("steeringOverlay").hasAttribute("hidden"),false);
    assert.equal(e.get("steeringCoordinates").attributes.transform,"translate(1600 0)","Guidance only appears over the right image");
    assert.equal(e.get("steeringOverlay").attributes.viewBox,"0 0 3200 640");
    assert.equal(e.get("steeringLine").attributes.points,"800,620 850,420 930,200");
    assert(e.get("guidanceState").textContent.includes("右轉"));
    assert.equal(e.get("steeringTarget").attributes.cx,"850");
    assert.equal(e.get("steeringTarget").attributes.cy,"420","The lookahead marker uses target, not the final path vertex");
    assert.equal(e.get("steeringTargetLabel").hasAttribute("hidden"),false);
    assert.equal(e.get("guidanceGeometry").textContent,"雙線可見 31–97% · 前視點 66%（畫面由上往下）");
    context.meta.guidance.state="preview";context.meta.guidance.control_eligible=false;run("drawGuidance(meta)");
    assert.equal(e.get("steeringLine").attributes["stroke-dasharray"],"none","A fresh visible direction stays clear even when autonomous driving is ineligible");
    assert(e.get("guidanceState").textContent.includes("預估右轉"));
    assert(!e.get("guidanceState").textContent.includes("不能據此啟動"),"The direction legend is independent from the control eligibility panel");
    context.meta.age_ms=350;run("drawGuidance(meta)");
    assert.equal(e.get("steeringLine").attributes["stroke-dasharray"],"20 16","Stale direction previews are still visibly distinguished");
    context.meta.guidance.target=null;run("drawGuidance(meta)");
    assert.equal(e.get("steeringTarget").hasAttribute("hidden"),true,"Missing target cannot be replaced by an invented path-end lookahead");
    assert.equal(e.get("steeringTargetLabel").hasAttribute("hidden"),true);
    assert(e.get("guidanceGeometry").textContent.includes("前視點未提供"));
    context.meta.age_ms=2001;run("drawGuidance(meta)");assert.equal(e.get("steeringOverlay").hasAttribute("hidden"),true);
    context.meta.age_ms=10;context.meta.guidance.path[0]=[-10,620];run("drawGuidance(meta)");assert.equal(e.get("steeringOverlay").hasAttribute("hidden"),true,"Invalid coordinates cannot draw over the other image");
    assert.equal(run('readFrameMetadata("bad header")'),null);
    run('hide("相機已停止")');assert.equal(e.get("steeringOverlay").hasAttribute("hidden"),true);
    context.meta.guidance.path[0]=[800,620];run("drawGuidance(meta)");
    assert.equal(svg.hasAttribute("hidden"),false,"A recovered frame removes the hidden attribute again");
    run("overlayTime=Date.now()-2100");intervals.find(item=>item.ms===100).callback();
    assert.equal(svg.hasAttribute("hidden"),true,"The stale-frame watchdog must also hide the SVG through its attribute");
  }
  {
    const {context,elements:e,run,listeners}=harness();context.s=status();run("applyStatus(s)");
    run('hide("暫無畫面")');assert.equal(e.get("driveStart").disabled,true,"Starting requires a visible camera image");
    e.get("frame").hidden=false;run("controls()");assert.equal(e.get("driveStart").disabled,false);
    const start=deferred(),calls=[];
    context.fetch=url=>{calls.push(url);return url==="/api/drive/start"?start.promise:Promise.resolve(response(status()));};
    const pending=run('driveAction("/api/drive/start")');context.document.hidden=true;listeners.visibilitychange();
    assert.equal(calls.at(-1),"/api/drive/stop","Hiding the page cancels even a start request still in flight");
    const late=status();late.drive.active=true;late.drive.run_id=8;late.drive.owner_confirmed=true;start.resolve(response(late));await pending;
    await new Promise(resolve=>setImmediate(resolve));assert.equal(run("ownsDrive"),false);
    context.s=status();context.s.drive.active=true;context.s.drive.commanded={pwm:40,turn:20};run("applyStatus(s);disconnected()");
    assert.equal(e.get("driveCommand").textContent,"狀態未知","Network loss must not repeat a stale actuator command as current");
  }
  {
    const {context,elements:e,run}=harness(),decode=deferred();let now=1000;
    context.Date=class extends Date {static now(){return now;}};
    context.URL=class extends URL {static createObjectURL(){return "blob:matched-frame";}static revokeObjectURL(){}};
    context.Image=class {decode(){return decode.promise;}};
    const s=status();s.metrics.guidance={state:"both",direction:"left",path:[[100,600],[50,200]]};
    const meta={seq:23,width:1600,height:640,age_ms:10,guidance:{state:"both",direction:"right",confidence:80,reason:"左右標線可用",path:[[800,620],[930,200]]}};
    context.fetch=async url=>url==="/api/status"?response(s):{ok:true,headers:{get(name){assert.equal(name,"X-Frame-Metadata");return JSON.stringify(meta);}},blob:async()=>({})};
    const polling=run("poll()");await new Promise(resolve=>setImmediate(resolve));
    assert.equal(e.get("steeringLine").attributes.points,undefined,"Guidance cannot render before its JPEG is decoded");
    now=1350;decode.resolve();await polling;
    assert.equal(e.get("steeringLine").attributes.points,"800,620 930,200","Overlay comes from JPEG metadata, never a different status frame");
    assert.equal(e.get("frame").src,"blob:matched-frame");
    assert.equal(e.get("steeringOverlay").style.opacity,".45","JPEG transfer/decode time counts toward overlay staleness");
    assert.equal(e.get("driveStart").disabled,true,"Start button ages out during a slow frame transfer");
  }
  {
    const {context,elements:e,run}=harness();
    context.s=status();context.s.drive.can_start=false;
    context.s.metrics.guidance={state:"preview",direction:"right",preview_correction:.22,correction:null,control_eligible:false,control_reason:"近側可見範圍不足，自走暫停",reason:"可見雙線可估方向",path:[[800,560],[930,260]],target:[880,420],observed_y:[260,560]};
    run("applyStatus(s)");
    assert.equal(e.get("driveSuggestion").textContent,"右轉","Preview direction does not disappear when motor correction is null");
    assert.equal(e.get("driveEligibility").textContent,"幾何條件未符合");
    assert.equal(e.get("driveVisionReason").textContent,"近側可見範圍不足，自走暫停","Control reason is shown separately from the preview's reason");
    assert.equal(e.get("driveStart").disabled,true,"A visible direction never overrides backend start refusal");
    context.s.metrics.guidance.direction="left";context.s.metrics.guidance.control_eligible=true;run("applyStatus(s)");
    assert.equal(e.get("driveSuggestion").textContent,"左轉");
    assert.equal(e.get("driveEligibility").textContent,"幾何條件已符合");
    assert.equal(e.get("driveStart").disabled,true,"Geometry eligibility alone does not override backend UART/readiness checks");
    context.s.drive.can_start=true;run("applyStatus(s)");assert.equal(e.get("driveStart").disabled,false);
    context.s.age_ms=301;run("applyStatus(s)");assert.equal(e.get("driveStart").disabled,true,"Backend readiness never overrides stale frames");
    context.s.age_ms=10;context.s.metrics.guidance.direction="straight";context.s.metrics.guidance.control_eligible=false;run("applyStatus(s)");
    assert.equal(e.get("driveSuggestion").textContent,"直行","Straight preview remains visible while autonomous driving is blocked");
    assert(html.includes("預估方向<strong"));assert(html.includes("自走條件<strong"));
  }
  {
    const {context,elements:e,run}=harness();
    const fresh=()=>{
      context.s=status();context.s.metrics.guidance={state:"both",direction:"right",control_eligible:true,control_reason:"雙側標線符合循跡幾何",path:[[800,620],[920,200]]};
      e.get("frame").hidden=false;run("applyStatus(s)");
      assert.equal(e.get("driveSuggestion").textContent,"右轉");
      assert.equal(e.get("driveEligibility").textContent,"幾何條件已符合");
    };
    for(const hide of ['disconnected()','hide("相機已停止")']){
      fresh();run(hide);
      assert.equal(e.get("driveSuggestion").textContent,"等待影像","Disconnected/hidden preview cannot retain an old direction");
      assert.equal(e.get("driveEligibility").textContent,"等待新影像","Disconnected/hidden preview cannot retain an old eligibility");
      assert(!e.get("driveVisionReason").textContent.includes("符合循跡幾何"),"Old successful geometry reason is cleared");
      assert.equal(e.get("driveStart").disabled,true);
    }
    for(const state of ["stopped","stale","error"]){
      fresh();context.s.state=state;run("applyStatus(s)");
      assert.equal(e.get("driveSuggestion").textContent,"等待影像");
      assert.equal(e.get("driveEligibility").textContent,"等待新影像","Non-running status cannot reuse retained metrics to claim eligibility");
    }
    fresh();context.s.age_ms=301;run("applyStatus(s)");
    assert.equal(e.get("driveSuggestion").textContent,"右轉 · 舊影像","Stale direction may be previewed only with an explicit age label");
    assert.equal(e.get("driveEligibility").textContent,"等待新影像");
    assert(e.get("driveVisionReason").textContent.includes("舊影像"));
    fresh();run("lastOK=Date.now()-350;driveControls()");
    assert.equal(e.get("driveSuggestion").textContent,"右轉 · 舊影像","Text ages out between HTTP polls too");
    assert.equal(e.get("driveEligibility").textContent,"等待新影像");
    context.s.age_ms=2100;run("applyStatus(s)");assert.equal(e.get("driveSuggestion").textContent,"等待影像");
    context.s.age_ms=null;run("applyStatus(s)");assert.equal(e.get("driveEligibility").textContent,"等待新影像");
  }
  {
    const {context,elements:e,run}=harness();context.s=status();
    context.s.drive.vehicle={state:0,state_name:"已鎖定"};context.s.drive.can_start=false;
    const stopped={at:"2026-10-21T12:30:00Z",reason:"視覺條件失效，已停車",code:"lane_single",was_active:true,vision:{frame_age_ms:137,geometry_state:"single",geometry_reason:"只看見單側標線",detections:1},uart:{link:"connected",vehicle_state:2},commanded:{pwm:38,turn:12}};
    context.s.drive.last_stop=stopped;run("applyStatus(s)");
    assert.equal(e.get("driveLink").textContent,"已連接 · 車輛已鎖定","A locked vehicle must not be described as disconnected UART");
    assert.equal(e.get("driveState").textContent,"車輛已鎖定");
    assert(e.get("driveMessage").textContent.includes("UART 仍保持連接"));
    assert.equal(e.get("driveRearm").disabled,false);
    assert.equal(e.get("driveStopInfo").hidden,false);
    assert.equal(e.get("driveStopReason").textContent,"視覺條件失效，已停車");
    assert.equal(e.get("driveStopVision").textContent,"停車當時：影像 137 ms · 辨識 1 段標線 · 只看見單側標線");
    context.s.metrics.guidance={state:"both",control_eligible:true,direction:"straight",control_reason:"雙側標線恢復正常"};context.s.age_ms=10;run("applyStatus(s)");
    assert.equal(e.get("driveStopReason").textContent,"視覺條件失效，已停車","New good images cannot erase the original stop reason");
    assert(e.get("driveStopVision").textContent.includes("137 ms"),"The diagnostic must keep stop-time image age, not today's frame age");
    const calls=[];context.fetch=async(url,options)=>{calls.push({url,body:JSON.parse(options.body)});const s=status();s.drive.link="probing";s.drive.can_start=false;s.drive.last_stop=stopped;return response(s);};
    await run('$("driveRearm").onclick()');
    assert.deepEqual(calls,[{url:"/api/drive/rearm",body:{}}],"Rearm only requests a neutral handshake; it never posts start");
    assert.equal(run("ownsDrive"),false,"Rearm does not acquire a drive owner");
    assert.equal(e.get("driveRearm").disabled,true);assert.equal(e.get("driveStart").disabled,true);
    context.s=status();context.s.drive.last_stop=stopped;run("applyStatus(s)");
    assert.equal(e.get("driveRearm").disabled,true,"Ready vehicles do not need rearming");
    assert.equal(e.get("driveStart").disabled,false,"A ready vehicle still requires a separate start click");
    assert.equal(calls.length,1);assert.equal(run("ownsDrive"),false);
    run("disconnected()");assert.equal(e.get("driveLink").textContent,"連線待確認");
    assert(e.get("driveStopVision").textContent.includes("只看見單側標線"),"Connection loss preserves the last confirmed diagnostic");
  }
  {
    const {context,elements:e,run}=harness(),calls=[];context.fetch=async url=>{calls.push(url);return response(status());};
    for(const [active,link,state] of [[true,"connected",0],[false,"disconnected",0],[false,"handshake",0],[false,"connected",1],[false,"connected",2]]){
      context.s=status();Object.assign(context.s.drive,{active,link,vehicle:{state}});run("applyStatus(s)");
      assert.equal(e.get("driveRearm").disabled,true,`Rearm rejects active=${active}, link=${link}, state=${state}`);
      await run('driveAction("/api/drive/rearm")');
    }
    assert.deepEqual(calls,[],"Disabled rearm cannot be dispatched through its action handler either");
    context.s=status();context.s.drive.vehicle={state:0};run("applyStatus(s);disconnected()");
    assert.equal(e.get("driveRearm").disabled,true);
    context.s=status();context.s.drive.link="disconnected";context.s.drive.vehicle={state:0};run("applyStatus(s)");
    assert.equal(e.get("driveLink").textContent,"未連接","Actual UART disconnect remains distinct from vehicle lock");
  }
  {
    const {context,elements:e,run,listeners}=harness();context.s=status();run("applyStatus(s)");
    const calls=[];let waiting=false;
    context.fetch=async(url,options)=>{
      calls.push({url,body:JSON.parse(options.body)});
      const s=status();s.drive.active=url!=="/api/drive/stop";s.drive.run_id=42;s.drive.owner_confirmed=url==="/api/drive/start";
      s.drive.vision_waiting=waiting&&s.drive.active;s.drive.commanded={pwm:waiting?0:38,turn:0};
      s.drive.message=waiting?"單幀漏檢，減速等待下一張影像":"循跡中";
      return response(s);
    };
    await run('driveAction("/api/drive/start")');assert.equal(run("ownsDrive"),true);
    waiting=true;await run("driveHeartbeat()");
    assert.equal(e.get("driveState").textContent,"減速等待車道");assert.equal(e.get("driveState").dataset.state,"waiting");
    assert.equal(e.get("driveCommand").textContent,"中立減速","Neutral ramp-down must not be presented as an already stopped vehicle");
    assert.equal(e.get("driveMessage").textContent,"單幀漏檢，減速等待下一張影像");
    assert.equal(e.get("driveRearm").disabled,true);assert.equal(e.get("driveStart").disabled,true);
    assert.equal(run("ownsDrive"),true);assert.equal(run("ownedRunId"),42,"A recoverable wait retains the same run owner");
    await run("driveHeartbeat()");assert.equal(calls.at(-1).url,"/api/drive/heartbeat","Waiting runs must keep their lease alive");
    waiting=false;await run("driveHeartbeat()");
    assert.equal(e.get("driveState").textContent,"循跡中 · 本頁控制");assert(e.get("driveCommand").textContent.includes("PWM 38"));
    assert.equal(calls.filter(call=>call.url==="/api/drive/start").length,1,"Recovery follows the existing run and never sends a new start");
    assert.equal(run("ownedRunId"),42);
    waiting=true;await run("driveHeartbeat()");context.document.hidden=true;listeners.visibilitychange();
    assert.equal(calls.at(-1).url,"/api/drive/stop","Waiting still stops immediately when its owner page goes into the background");
    assert.equal(run("ownsDrive"),false);await new Promise(resolve=>setImmediate(resolve));
    context.s=status();context.s.drive.vision_waiting=true;context.s.drive.vehicle={state:0};run("applyStatus(s)");
    assert.equal(e.get("driveState").textContent,"車輛已鎖定","An inactive locked vehicle cannot remain labeled as a recoverable wait");
    assert.equal(e.get("driveCommand").textContent,"停止");
    assert(html.includes("研發模式不檢查車道起步條件"));assert(html.includes("沒有新方向就保持上一次轉向"));
  }
  {
    const {context,elements:e,run}=harness();
    context.s=status();context.s.drive.active=true;context.s.drive.can_start=false;context.s.drive.control_mode="single";
    context.s.drive.commanded={pwm:60,turn:24};context.s.drive.status_age_ms=20;
    context.s.drive.vehicle={state:2,pwm:60,encoder_a:160,encoder_b:63};
    context.s.metrics.guidance={state:"tracked",direction:"right",control_eligible:true,control_reason:"單線接續"};
    run("applyStatus(s)");
    assert(e.get("driveState").textContent.includes("單線循跡"));
    assert.equal(e.get("driveEligibility").textContent,"單線估計 · 僅能接續");
    assert.equal(e.get("driveStart").disabled,true);
    assert.equal(e.get("driveReported").textContent,"60 / 255");assert.equal(e.get("driveEncoders").textContent,"160 / 63");
    context.meta={width:1600,height:640,age_ms:20,guidance:{...context.s.metrics.guidance,path:[[800,260],[850,180]],target:[850,180],observed_y:[58,260],confidence:70}};
    run("drawGuidance(meta)");
    assert.equal(e.get("steeringLine").attributes.stroke,"#f0bd69");
    assert.equal(e.get("steeringLine").attributes["stroke-dasharray"],"12 9");
    assert(e.get("guidanceState").textContent.includes("單線推估"));
    assert(e.get("guidanceGeometry").textContent.includes("單線參考範圍"));
    context.s.drive.status_age_ms=360;run("applyStatus(s)");assert.equal(e.get("driveReported").textContent,"—");
    run("disconnected()");assert.equal(e.get("driveEncoders").textContent,"—");
    assert(html.includes('value="60"> <output id="drivePwmValue">60</output>'));
  }
  {
    const {context,elements:e,run,listeners}=harness();
    context.s=status();context.s.state="stopped";context.s.age_ms=5000;
    context.s.drive.development_mode=true;context.s.drive.config.pwm=80;
    context.s.metrics.guidance={state:"none",control_eligible:false,direction:"unknown"};
    run("applyStatus(s)");
    assert.equal(e.get("driveStart").disabled,false,"Development start does not require a camera or lanes");
    assert.equal(e.get("driveEligibilityMetric").hidden,true);
    const calls=[];
    context.fetch=async url=>{
      calls.push(url);
      const result=structuredClone(context.s);
      result.drive.active=url==="/api/drive/start";
      result.drive.can_start=!result.drive.active;
      result.drive.owner_confirmed=true;result.drive.run_id=1;
      result.drive.control_mode=result.drive.active?"centred":"stopped";
      return response(result);
    };
    await run('driveAction("/api/drive/start")');
    assert.equal(run("ownsDrive"),true);
    context.document.hidden=true;listeners.visibilitychange();listeners.pagehide();
    await run("driveHeartbeat()");run("disconnected()");
    await new Promise(resolve=>setImmediate(resolve));
    assert.deepEqual(calls,["/api/drive/start"],"Background, page close, stale images and HTTP loss do not stop a latched run");
    assert(e.get("driveMessage").textContent.includes("可能仍持續輸出"));
    await run('haltDrive("手動停止")');
    assert.equal(calls.at(-1),"/api/drive/stop");
    assert.equal(run("ownsDrive"),false);
  }
  {
    const {context,elements:e,run,listeners}=harness();
    context.s=status();context.s.drive.development_mode=true;context.s.drive.active=true;
    context.s.drive.can_start=false;context.s.drive.control_mode="hold";
    context.s.drive.commanded={pwm:80,turn:24};
    run("applyStatus(s)");
    assert.equal(run("ownsDrive"),false,"A reloaded page can observe the existing run");
    assert(e.get("driveState").textContent.includes("保持上次轉向"));
    assert(e.get("driveCommand").textContent.includes("PWM 80"));
    const calls=[];context.fetch=async url=>{calls.push(url);return response({...context.s,drive:{...context.s.drive,active:false}});};
    listeners.pagehide();await run("driveHeartbeat()");
    assert.deepEqual(calls,[],"A new tab never sends an automatic start, stop or lease");
    await run('haltDrive("手動停止")');
    assert.deepEqual(calls,["/api/drive/stop"],"Any tab can still stop");
  }
  console.log("Preview UI checks passed: recording/focus, per-tab drive ownership, stale/start gating, emergency stop races, legacy heartbeat/visibility stop, development start without lanes, indefinite hold, cross-tab manual stop, and matched-frame guidance.");
}
main().catch(error => { console.error(error); process.exitCode = 1; });

"use strict";
const $ = id => document.getElementById(id);
const labels = {idle:"準備就緒",loading:"載入模型",warming:"GPU 暖機中",running:"測試進行中",paused:"已暫停",stopping:"正在停止",completed:"測試完成",stopped:"已停止",error:"測試失敗",disconnected:"連線中斷"};
const activeStates = new Set(["loading","warming","running","paused","stopping"]);
const stages = [["decode_ms","影片解碼","#718caa"],["preprocess_ms","前處理","#6cc6dc"],["inference_ms","模型推論","#a9ef80"],["postprocess_ms","遮罩處理","#d3bd78"],["render_ms","繪製","#b59cda"],["encode_ms","JPEG 編碼","#d58f9d"]];
let catalog, status, connected=false, busy=false, currentRun=null, sequence=0, objectUrl=null, historyKey=null, frameTimes=[], revision=0;
const fmt = (v,d=1) => typeof v === "number" && Number.isFinite(v) ? v.toFixed(d) : "—";
const duration = v => {v=Math.max(0,Math.floor(v||0));return `${String(Math.floor(v/60)).padStart(2,"0")}:${String(v%60).padStart(2,"0")}`;};
function setError(message){$("error").textContent=message||"";$("error").hidden=!message;}
function modeHelp(){const bench=$("mode").value==="benchmark";$("modeHelp").textContent=bench?"不等待影片時鐘，依序處理所有影格，量測最大處理速度。":"依影片幀率播放；效能不足時慢播，每幀都會辨識。";$("start").innerHTML=bench?"<span>▶</span> 開始 Benchmark":"<span>▶</span> 開始預覽";}
function controls(){
  const active=activeStates.has(status?.state);
  for(const id of ["video","backend","mode","confidence"])$(id).disabled=!connected||busy||active;
  $("start").disabled=!connected||busy||active||!catalog?.videos.length;
  $("pause").disabled=!connected||busy||!["running","paused"].includes(status?.state);
  $("pause").textContent=status?.state==="paused"?"繼續":"暫停";
  $("stop").disabled=!connected||busy||!active||status?.state==="stopping";
}
function videoInfo(){const v=catalog?.videos.find(v=>v.id===$("video").value);$("videoInfo").textContent=v?`${v.width} × ${v.height} · ${fmt(v.fps)} FPS · ${duration(v.duration)}`:"沒有影片";}
function clearFrame(){sequence=0;frameTimes=[];$("frame").hidden=true;$("placeholder").hidden=false;if(objectUrl){URL.revokeObjectURL(objectUrl);objectUrl=null;}$("frame").removeAttribute("src");}
function apply(s){
  const prior=status?.state;status=s;connected=true;
  const changedRun=currentRun!==s.run_id;
  if(changedRun){currentRun=s.run_id;clearFrame();revision++;}
  $("state").textContent=s.state==="warming"?`暖機 ${s.warmup_done} / ${catalog.warmup}`:labels[s.state]||s.state;$("state").dataset.state=s.state;
  if((activeStates.has(s.state)||changedRun)&&s.config.video){$("video").value=s.config.video;$("backend").value=s.config.backend;$("mode").value=s.config.mode;$("confidence").value=s.config.confidence;$("confidenceValue").value=fmt(s.config.confidence,2);modeHelp();videoInfo();}
  const v=catalog.videos.find(v=>v.id===s.config.video)||catalog.videos.find(v=>v.id===$("video").value);
  $("clipTitle").textContent=s.run_id?(v?.name||"影片"):"等待開始";
  $("runSettings").textContent=s.run_id?`本輪：${catalog.backends[s.config.backend]} · ${s.config.mode==="benchmark"?"全速 Benchmark":"原速預覽"} · 門檻 ${fmt(s.config.confidence,2)}`:"本輪設定會顯示在這裡";
  $("frameCount").textContent=`${s.summary.frames} / ${v?.frames||0} 幀`;
  $("videoTime").textContent=`${duration(s.state==="completed"?v?.duration:(s.latest.video_ms||0)/1000)} / ${duration(v?.duration)}`;
  $("progress").value=v?s.summary.frames/v.frames:0;
  $("detections").textContent=s.summary.frames?`${s.latest.instances} 個標線 · 遮罩 ${fmt(s.latest.mask_percent)}%`:s.state==="warming"?"暖機影格不計入測量":"尚未開始推論";
  $("inferenceFps").textContent=fmt(s.summary.inference_fps);$("pipelineFps").textContent=fmt(s.summary.pipeline_fps);
  $("p95").textContent=fmt(s.summary.stages.inference_ms?.p95);$("memory").textContent=s.rss_mb?fmt(s.rss_mb,0):"—";
  $("sampleCount").textContent=s.summary.frames?`${s.summary.frames} 幀 · 累積平均` : "暖機不計入統計";
  const sum=stages.reduce((n,[key])=>n+(s.summary.stages[key]?.mean||0),0);
  for(const [key] of stages){const value=s.summary.stages[key]?.mean;$(key+"Value").textContent=`${fmt(value)} ms`;$(key+"Bar").style.width=sum?`${(value||0)/sum*100}%`:"0";}
  if(s.error)setError(s.error);
  controls();
  if(!activeStates.has(s.state)&&s.report&&historyKey!==s.report){historyKey=s.report;refreshHistory();}
  if(prior!==s.state&&["paused","completed","stopped","error"].includes(s.state))frameTimes=[];
}
async function getJson(path){const r=await fetch(path,{cache:"no-store",signal:AbortSignal.timeout(5000)});const data=await r.json();if(!r.ok)throw Error(data.error||"連線失敗");return data;}
async function action(path,body={}){
  if(busy)return;busy=true;revision++;controls();setError("");
  try{const r=await fetch(path,{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(body),signal:AbortSignal.timeout(10000)});const data=await r.json();if(!r.ok)throw Error(data.error||"操作失敗");apply(data);}
  catch(e){setError(e.message);}
  finally{busy=false;revision++;controls();}
}
async function poll(){
  const requestRevision=revision;
  try{const s=await getJson("/api/status");if(requestRevision===revision&&!busy)apply(s);}
  catch(e){connected=false;$("state").textContent=labels.disconnected;$("state").dataset.state="disconnected";controls();}
  finally{setTimeout(poll,300);}
}
async function frames(){
  const run=currentRun, requestRevision=revision;
  try{
    if(connected&&run&&(activeStates.has(status.state)||status.sequence>sequence)){
      const r=await fetch(`/api/frame?run=${encodeURIComponent(run)}&after=${sequence}`,{cache:"no-store",signal:AbortSignal.timeout(3000)});
      if(r.status===200){const blob=await r.blob();if(run===currentRun&&requestRevision===revision&&r.headers.get("X-Run-ID")===run){
        const next=Number(r.headers.get("X-Frame-Sequence"));
        if(next>sequence){const url=URL.createObjectURL(blob);const image=new Image();image.src=url;await image.decode();
          if(run===currentRun&&requestRevision===revision){const old=objectUrl;objectUrl=url;$("frame").src=url;$("frame").hidden=false;$("placeholder").hidden=true;sequence=next;if(old)URL.revokeObjectURL(old);frameTimes.push(performance.now());}
          else URL.revokeObjectURL(url);
        }
      }}
    }
  }catch(e){/* Connection state is reported by the status poll. */}
  finally{const now=performance.now();frameTimes=frameTimes.filter(t=>now-t<2000);$("browserFps").textContent=fmt(frameTimes.length>=2?(frameTimes.length-1)/((now-frameTimes[0])/1000):0);setTimeout(frames,40);}
}
async function refreshHistory(){
  try{const rows=await getJson("/api/history"),fragment=document.createDocumentFragment();
    for(const r of rows){const tr=document.createElement("tr");
      const values=[new Date(r.created).toLocaleString("zh-TW",{hour12:false}),r.environment.device,`${r.config.mode==="benchmark"?"全速":"原速"} · ${labels[r.state]||r.state}`,String(r.summary.frames),fmt(r.summary.pipeline_fps),`${fmt(r.summary.stages.inference_ms?.p95)} ms`];
      values.forEach((value,i)=>{const td=document.createElement("td");td.textContent=value;if(i===0||i===1){const sub=document.createElement("small");sub.textContent=i===0?r.video.name:(catalog.backends[r.config.backend]||r.config.backend);td.append(sub);}if(i>=3)td.className="number";tr.append(td);});
      const td=document.createElement("td");for(const ext of ["json","csv"]){const a=document.createElement("a");a.href=`/api/reports/${encodeURIComponent(r.id)}.${ext}`;a.textContent=ext.toUpperCase();a.download="";td.append(a);}tr.append(td);fragment.append(tr);
    }
    $("history").replaceChildren(fragment);$("emptyHistory").hidden=rows.length>0;
  }catch(e){$("emptyHistory").hidden=false;$("emptyHistory").textContent="暫時無法讀取紀錄，請重新整理。";}
}
async function init(){
  for(const [key,label,color] of stages){const bar=document.createElement("div");bar.id=key+"Bar";bar.style.background=color;bar.style.width="0";$("stageBar").append(bar);const item=document.createElement("div");const span=document.createElement("span"),dot=document.createElement("i"),value=document.createElement("strong");dot.style.background=color;span.append(dot,document.createTextNode(label));value.id=key+"Value";value.textContent="— ms";item.append(span,value);$("stages").append(item);}
  try{catalog=await getJson("/api/catalog");for(const v of catalog.videos)$("video").add(new Option(v.name,v.id));for(const [key,label] of Object.entries(catalog.backends))$("backend").add(new Option(label,key));$("device").textContent=catalog.environment.device;connected=true;videoInfo();controls();await refreshHistory();poll();frames();}
  catch(e){setError("無法連接本機服務，請確認伺服器已啟動後重新載入頁面。");$("state").textContent=labels.disconnected;}
}
$("video").onchange=videoInfo;$("mode").onchange=modeHelp;$("confidence").oninput=()=>{$("confidenceValue").value=fmt(Number($("confidence").value),2);};
$("start").onclick=()=>action("/api/start",{video:$("video").value,backend:$("backend").value,mode:$("mode").value,confidence:Number($("confidence").value)});
$("pause").onclick=()=>action(status?.state==="paused"?"/api/resume":"/api/pause");$("stop").onclick=()=>action("/api/stop");$("refreshHistory").onclick=refreshHistory;
init();

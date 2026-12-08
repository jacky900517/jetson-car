// Run from lane-preview with: gjs test_ui.js
const GLib=imports.gi.GLib, ByteArray=imports.byteArray;
const [ok,bytes]=GLib.file_get_contents('index.html');
if(!ok)throw Error('Cannot read index.html');
const html=ByteArray.toString(bytes);
const source=html.split('<script>')[1].split('</script>')[0];
const ids=Array.from(html.matchAll(/id="([^"]+)"/g),m=>m[1]);
function element(id){return {id,tagName:'DIV',value:'',textContent:'',innerHTML:'',disabled:false,dataset:{},style:{setProperty(){}},classes:new Set(),classList:{add(){},remove(){},toggle(){}},events:{},addEventListener(name,fn){this.events[name]=fn},setAttribute(){}}}
const els=Object.fromEntries(ids.map(id=>[id,element(id)]));
const tabs=['compare','mask','raw'].map(view=>Object.assign(element(view),{tagName:'BUTTON',dataset:{view}}));
const document={getElementById(id){if(!els[id])throw Error('Missing '+id);return els[id]},querySelectorAll(){return tabs},documentElement:{style:{setProperty(){}}},fullscreenElement:null,addEventListener(){},hidden:false};
const settings={white_min:180,saturation_max:90,roi_top:35,lookahead:65,camera_center:50,deadband:3,focus_mode:'keep',focus_position:240};
const baseline={camera_state:'running',direction:'left',state:'both',correction:-25,confidence:80,fps:8.3,processing_ms:12,seq:3,settings,source_mode:'camera',width:640,height:480,reason:'paired'};
const fetch=async()=>({ok:true,json:async()=>({...baseline,camera_state:'stopped'})});
const fn=new Function('document','fetch','setTimeout','setInterval','clearTimeout','AbortSignal','performance','crypto','window','navigator','Blob',source+'\nreturn {render,readSettings};');
const app=fn(document,fetch,()=>0,()=>0,()=>{}, {timeout:()=>null},{now:()=>1000},{getRandomValues:a=>a.fill(1)},{addEventListener(){}},{sendBeacon(){}},function(){});
function check(condition,message){if(!condition)throw Error(message)}
for(const [direction,label] of [['left','向左修正'],['right','向右修正'],['straight','保持方向']]){
 app.render({...baseline,direction});check(els.direction.textContent===label,direction+' label');
 check(els.fps.textContent==='8.3','Actual fps');
}
for(const state of ['stale','stopped','error']){
 app.render({...baseline,camera_state:state});check(els.arrow.textContent==='—',state+' clears direction');
 check(els.fps.textContent==='—',state+' clears fps');
}
app.render({...baseline,direction:'unknown',state:'partial'});
check(els.direction.textContent==='無法判定方向','single line indication');
tabs[1].onclick();check(els.screen.dataset.view==='mask','mask view');
tabs[2].onclick();check(els.screen.dataset.view==='raw','raw view');
els.roi_top.value='75';els.lookahead.value='65';els.roi_top.events.input();
check(Number(els.lookahead.value)===83,'Lookahead constrained to ROI');
print('UI logic OK: direction labels, FPS, stale/stop/error, single line, display modes, ROI controls');

const drive={link:'connected',active:false,can_start:true,message:'ready',port:'/dev/ttyTHS1',status_age_ms:10,config:{pwm:40,gain:1.2,damping:.06,max_turn:90,min_quality:35,invert_steering:false},commanded:{pwm:0,turn:0},vehicle:{state_name:'已就緒',pwm:0,servo_angle:65,reason_name:'正常'}};
app.render({...baseline,drive});check(!els['drive-start'].disabled,'ready enables start');
app.render({...baseline,drive:{...drive,active:true,commanded:{pwm:40,turn:-30}}});
check(els['drive-start'].disabled,'driving disables repeat start');check(els['white_min'].disabled,'driving locks settings');check(els['car-turn'].textContent.includes('左'),'left steering command');
app.render({...baseline,drive:{...drive,link:'error',can_start:false,status_age_ms:999}});
check(els['drive-start'].disabled,'lost link blocks start');check(els['car-pwm'].textContent==='—','stale feedback is cleared');
print('UART UI logic OK');

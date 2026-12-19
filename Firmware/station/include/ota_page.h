#pragma once
#include <Arduino.h>

namespace station {
#ifdef WCH_COMPACT_WEB
#include "ota_page.inc"
#else
static const char kOtaPage[] PROGMEM = R"HTML(<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover"><meta name="theme-color" content="#f2f6f3"><title>Firmware updates · W-Charger</title>
<script>(()=>{let m='system';try{m=localStorage.getItem('wcharger-theme')||'system'}catch(e){}const q=matchMedia('(prefers-color-scheme: dark)'),a=()=>{const t=m==='system'?(q.matches?'dark':'light'):m;document.documentElement.dataset.theme=t;document.documentElement.dataset.themeMode=m;document.querySelector('meta[name="theme-color"]').content=t==='dark'?'#0e1613':'#f2f6f3';document.querySelectorAll('.themeMode').forEach(s=>s.value=m)};window.wchargerTheme={bind(){document.querySelectorAll('.themeMode').forEach(s=>{s.value=m;s.onchange=()=>{m=s.value;try{m==='system'?localStorage.removeItem('wcharger-theme'):localStorage.setItem('wcharger-theme',m)}catch(e){}a()}});q.addEventListener?.('change',()=>{if(m==='system')a()});a()}};a()})();</script>
<style>
:root{--bg:#f2f6f3;--card:#fff;--surface:#f6f9f7;--line:#d6e2da;--ink:#152a20;--muted:#506458;--brand:#12683f;--brand2:#e1f3e8;--danger:#a42a20;--dangerbg:#fff0ee;--warn:#946200;--warnbg:#fff5d8;color-scheme:light}
html[data-theme=dark]{--bg:#0e1613;--card:#17221e;--surface:#101b17;--line:#35493f;--ink:#eff8f2;--muted:#aec4b7;--brand:#81e0aa;--brand2:#213f31;--danger:#ffaca0;--dangerbg:#3d1e1c;--warn:#ffd479;--warnbg:#3b3119;color-scheme:dark}
*{box-sizing:border-box}
body{margin:0;min-height:100vh;background:var(--bg);color:var(--ink);font:15px/1.45 system-ui,-apple-system,Segoe UI,sans-serif}
button,input,select{font:inherit}
:focus,:focus-visible{outline:none}
.top{position:sticky;top:0;z-index:4;display:flex;align-items:center;justify-content:space-between;min-height:66px;padding:10px max(18px,calc((100vw - 1160px)/2));border-bottom:1px solid var(--line);background:var(--card)}
.logo{display:flex;align-items:center;gap:11px;color:var(--ink);text-decoration:none}
.mark{display:grid;place-items:center;width:42px;height:42px;border-radius:14px;background:#12683f;color:#fff;font-size:20px;font-weight:900}
.logo b{font-size:18px}.logo small{display:block;color:var(--muted)}
.nav{display:flex;align-items:center;gap:7px}
.nav :is(button,.navLink){display:inline-flex;align-items:center;gap:7px;min-height:44px;padding:0 12px;border:0;border-radius:10px;background:transparent;color:var(--muted);font:600 14px system-ui,-apple-system,Segoe UI,sans-serif;text-decoration:none;cursor:pointer}
.nav :is(button,.navLink):hover,.themeControl:hover{background:var(--surface);color:var(--ink)}
.nav .on{background:var(--brand2);color:var(--brand)}
.themeControl{display:inline-flex;align-items:center;min-height:44px;margin:0;padding:0;border-radius:11px;overflow:hidden}
.themeMode{display:block;width:auto;min-width:88px;min-height:44px;margin:0;padding:0 6px;border:0;border-radius:11px;background:var(--surface);color:var(--ink);font-size:13px;cursor:pointer}
main{max-width:1160px;margin:auto;padding:22px 18px 60px}
.hero{display:flex;align-items:flex-end;justify-content:space-between;gap:18px;margin:0 0 22px}
h1{margin:0 0 6px;font-size:clamp(28px,4vw,36px);line-height:1.15;letter-spacing:-.03em}
h2{margin:0 0 4px;font-size:21px;letter-spacing:-.03em}
.muted,.cardDescription{color:var(--muted)}.cardDescription{font-size:13px}
.heroBadge{display:inline-flex;align-items:center;gap:7px;padding:9px 13px;border:1px solid var(--line);border-radius:999px;background:var(--card);color:var(--muted);white-space:nowrap}
.heroBadge i{width:8px;height:8px;border-radius:50%;background:#2fb46e}
.layout{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:18px;align-items:stretch}
.layout:has(#job[hidden])>.uploadCard{grid-column:1/-1}
.wide{grid-column:1/-1}
.card{min-width:0;padding:clamp(16px,2vw,24px);border:1px solid var(--line);border-radius:18px;background:var(--card)}
.cardHead{display:flex;align-items:flex-start;justify-content:space-between;gap:12px;margin-bottom:16px}
.slotGrid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:14px}
.slotCard{display:flex;flex-direction:column;gap:10px;padding:15px;border:1px solid var(--line);border-radius:14px;background:var(--surface)}
.slotHead{display:flex;align-items:center;justify-content:space-between;gap:10px;flex-wrap:wrap}
.slotMeta{display:flex;flex-wrap:wrap;gap:8px;align-items:center;font-size:13px;color:var(--muted)}
.chip{display:inline-flex;align-items:center;padding:3px 9px;border-radius:999px;background:var(--brand2);color:var(--brand);font-size:12px;font-weight:700}
.chip.mutedChip{background:var(--card);border:1px solid var(--line);color:var(--muted);font-weight:600}
.chip.warn{background:var(--warnbg);color:var(--warn)}
.slotActions{display:flex;justify-content:space-between;align-items:center;gap:10px;margin-top:auto}
#upload label{display:block;margin:16px 0 6px;color:var(--muted);font-size:14px;font-weight:650}
#upload label:first-child{margin-top:0}
input:not([type=checkbox],[type=radio]),select{width:100%;min-height:44px;padding:10px 12px;border:1px solid var(--line);border-radius:11px;background:var(--surface);color:var(--ink);font-size:16px;outline:0}
select:focus,input:focus{border-color:var(--brand)}
#file{border:1px dashed var(--brand);padding:14px;font-size:14px;transition:background .15s,border-color .15s}
#file.dropReady{background:var(--brand2)}
#file::file-selector-button{padding:10px 12px;border:0;border-radius:8px;background:var(--brand2);color:var(--brand);font-weight:650;margin-right:12px;cursor:pointer}
.hint{margin-top:6px;font-size:12px;color:var(--muted)}
.btn{display:inline-flex;align-items:center;justify-content:center;min-height:44px;margin-top:16px;padding:10px 15px;border:0;border-radius:11px;background:var(--brand);color:var(--card);font-weight:750;text-decoration:none;cursor:pointer}
.btn.danger{background:var(--dangerbg);color:var(--danger)}
.btn.sm{margin-top:0;min-height:38px;padding:6px 12px;font-size:13px}
.btn:disabled,button:disabled{opacity:.52;cursor:not-allowed}
.btn:enabled:hover,.pickNode:enabled:hover,.retryNode:enabled:hover{box-shadow:inset 0 0 0 2px var(--brand)}
#submit{width:100%}
.preflight{display:flex;flex-direction:column;gap:10px;margin-block:18px}
.preflight>div{display:flex;justify-content:space-between;align-items:center;gap:16px;padding:12px 14px;border:1px solid var(--line);border-radius:12px;background:var(--surface)}
.preflight>div>*{margin:0;font-size:14px}
.preflight span{color:var(--muted)}
.preflight b{text-align:right;overflow-wrap:anywhere}
.message{display:none;align-items:flex-start;gap:11px;margin-top:14px;padding:13px 15px;border-radius:13px}
.message.on{display:flex}
.message.info{background:var(--brand2);color:var(--brand)}
.message.warn{background:var(--warnbg);color:var(--warn)}
.message.bad{background:var(--dangerbg);color:var(--danger)}
.messageIcon{font-size:17px;line-height:1.3}.message b,.message small{display:block}.message small{margin-top:2px;color:var(--ink)}
#job{display:flex;flex-direction:column}
#job[hidden]{display:none}
#jobTitle{overflow-wrap:anywhere}
.progressTop{display:flex;align-items:center;justify-content:space-between;gap:12px;margin-bottom:9px}
.progressTrack{height:12px;overflow:hidden;border-radius:999px;background:var(--line)}
.progressTrack i{display:block;width:0;height:100%;border-radius:inherit;background:var(--brand);transition:width .25s ease-out}
.stages{display:grid;grid-template-columns:repeat(5,minmax(0,1fr));gap:6px;margin:18px 0 14px}
.stage{position:relative;padding:12px 2px 0;color:var(--muted);font-size:11px;text-align:center}
.stage:before{content:"";position:absolute;top:0;left:0;width:100%;height:5px;border-radius:999px;background:var(--line)}
.stage.done:before,.stage.active:before{background:var(--brand)}
.stage.active{color:var(--brand);font-weight:800}
.stage.failed{color:var(--danger)}.stage.failed:before{background:var(--danger)}
.stateBadge{display:inline-flex;align-items:center;gap:7px;padding:5px 10px;border-radius:999px;background:var(--brand2);color:var(--brand);font-size:12px;font-weight:750;white-space:nowrap}
.stateBadge:before{content:"";width:7px;height:7px;border-radius:50%;background:currentColor}
.stateBadge.warn{background:var(--warnbg);color:var(--warn)}
.stateBadge.bad{background:var(--dangerbg);color:var(--danger)}
.stateBadge.idle{background:var(--surface);border:1px solid var(--line);color:var(--muted)}
.reason{margin:12px 0 20px;padding:13px;border-radius:12px;background:var(--surface);color:var(--muted);font-size:14px;line-height:1.5}
#cancel{margin-top:auto;align-self:flex-start}
.scroll{overflow:auto}
table{width:100%;border-collapse:collapse}
th,td{padding:12px 8px;border-bottom:1px solid var(--line);text-align:left;white-space:nowrap}
th{color:var(--muted);font-size:12px;font-weight:700}
tbody tr:last-child td{border-bottom:0}
.sensorName{font-weight:750}
.sensorMac,code{color:var(--muted);font:11px ui-monospace,SFMono-Regular,Consolas,monospace}
.versionBadge{display:inline-flex;padding:4px 8px;border-radius:999px;background:var(--brand2);color:var(--brand);font-size:12px;font-weight:800}
.versionBadge.legacy{background:var(--surface);color:var(--muted)}
.actionGroup{display:inline-flex;gap:6px;align-items:center}
.pickNode,.retryNode{min-height:40px;padding:0 13px;border:0;border-radius:9px;background:var(--brand2);color:var(--brand);font-size:13px;font-weight:650;cursor:pointer}
.retryNode{background:var(--warnbg);color:var(--warn)}
.empty{padding:24px;text-align:center;color:var(--muted)}
[hidden]{display:none!important}
@media(prefers-reduced-motion:reduce){*{animation:none!important;transition:none!important}}
@media(max-height:480px){.top{position:relative}}
@media(max-width:860px){.layout,.slotGrid{grid-template-columns:minmax(0,1fr)}#job{order:-1}}
@media(max-width:760px){
  .top{position:relative;display:block;padding:10px 12px 6px}
  .top .logo{width:fit-content;min-height:44px}
  .top .nav{display:flex;width:100%;margin-top:7px;gap:2px;justify-content:space-between}
  .top .themeControl{position:absolute;top:10px;right:12px;min-width:88px;height:44px}
  .nav .themeMode{width:100%}
  .top .nav :is(button,.navLink){min-width:0;font-size:13px;padding:0 6px;flex:auto;justify-content:center}
  main{padding:16px 12px 60px}
  .hero{align-items:flex-start;flex-direction:column;gap:10px}
}
@media(max-width:620px){
  .scroll table,tbody{display:block;width:100%;min-width:0}
  thead{display:none}
  tbody tr{display:grid;grid-template-columns:1fr auto;gap:2px 10px;border-top:1px solid var(--line);padding:12px 0;align-items:center}
  tbody td{border:none;padding:3px 0;white-space:normal;overflow-wrap:anywhere}
  td:nth-child(2),td:nth-child(3),td:nth-child(4){grid-column:1}
  td:nth-child(3):before{content:"FW ";color:var(--muted)}
  td:last-child{grid-row:1/5;grid-column:2;align-self:center}
  .stages{gap:4px}.stage{font-size:10px;overflow-wrap:anywhere}
}
</style></head><body>
<header class="top"><a class="logo" href="/dashboard"><div class="mark">⚡</div><div><b>W-Charger</b><small>Station</small></div></a><nav class="nav" aria-label="Main navigation"><a class="navLink" href="/dashboard" aria-label="Overview"><span>Overview</span></a><a class="navLink" href="/dashboard#settings" aria-label="Settings"><span>Settings</span></a><a class="navLink on" href="/updates" aria-current="page" aria-label="Firmware updates"><span>Updates</span></a><button id="logoutLink" class="navLink" type="button" hidden aria-label="Sign out"><span>Sign out</span></button><label class="themeControl" for="otaTheme"><select id="otaTheme" class="themeMode" aria-label="Color theme"><option value="system">System</option><option value="light">Light</option><option value="dark">Dark</option></select></label></nav></header>
<main>
<div class="hero"><div><h1>Firmware updates</h1><div class="muted">Stage signed PCB V3 and PCB V4 packages together. Matching sensors update automatically on their next contact.</div></div><div class="heroBadge"><i></i><span id="otaReady">Checking update service</span></div></div>
<div class="layout">
<section id="slotsCard" class="card wide" hidden><div class="cardHead"><div><h2>Staged firmware slots</h2><div class="cardDescription">Both PCB V3 and PCB V4 packages stay compressed in station flash and roll out automatically one node at a time.</div></div></div><div id="slotsGrid" class="slotGrid"></div></section>
<section class="card uploadCard"><div class="cardHead"><div><h2>Stage firmware</h2><div class="cardDescription">Select one or both signed .ota files (PCB V3 and/or PCB V4) and verify compatibility before staging.</div></div></div><form id="upload"><label for="target">1. Update target</label><select id="target" required></select><label for="file">2. Select signed .ota package(s)</label><input id="file" type="file" accept=".ota" multiple required><div class="hint">Tip: You can pick or drop both V3 and V4 .ota packages at once in automatic fleet mode.</div><div class="preflight"><div><span>Installed</span><b id="installedValue">—</b></div><div><span>Package</span><b id="packageValue">Select a file</b></div><div><span>Compatibility</span><b id="compatibilityValue">Not checked</b></div></div><div id="preflightMessage" class="message" role="status"></div><button id="submit" class="btn" type="submit">Upload and stage</button></form><div id="uploadMessage" class="message" role="alert"></div><div id="statusMessage" class="message" role="status" aria-live="polite"></div></section>
<section id="job" class="card" hidden><div class="cardHead"><div><h2 id="jobTitle">Update progress</h2><div class="cardDescription">Live transfer status reported by the sensor</div></div></div><div class="progressTop"><span id="stateBadge" class="stateBadge">Waiting</span><b id="percent">0%</b></div><div class="progressTrack" role="progressbar" aria-label="Firmware transfer progress" aria-valuemin="0" aria-valuemax="100"><i id="progress"></i></div><div class="stages"><div class="stage" data-stage="0">Queued</div><div class="stage" data-stage="1">Transfer</div><div class="stage" data-stage="2">Verify</div><div class="stage" data-stage="3">Restart</div><div class="stage" data-stage="4">Confirmed</div></div><div id="bytes" class="muted"></div><div id="jobReason" class="reason"></div><button id="cancel" class="btn danger" type="button">Cancel pending update</button></section>
<section class="card wide"><div class="cardHead"><div><h2>Sensor fleet</h2><div class="cardDescription">Installed versions and automatic rollout state reported by each sensor.</div></div></div><div class="scroll"><table><thead><tr><th>Sensor</th><th>Board</th><th>Software</th><th>Rollout status</th><th>Action</th></tr></thead><tbody id="nodes"></tbody></table></div></section>
</div></main>
<script>
const $=id=>document.getElementById(id),esc=s=>String(s??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const fmtKb=b=>b>=1024?(b/1024).toFixed(0)+' KB':b+' B';
let csrf='',busy=false,refreshActive=false,lastSensorStatus=0,selection=new URLSearchParams(location.search).get('mac')||'',otaData={nodes:[]},statusData={sensors:[]},selectedPackages=[],selectedFiles=[],packageRequest=0,cancelActive=false,targetSig='',nodesSig='',slotsSig='';
wchargerTheme.bind();

async function json(url){const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),6000);try{const r=await fetch(url,{cache:'no-store',signal:controller.signal});if(r.status===401){location.replace('/login');throw Error('Authentication required')}if(!r.ok)throw Error('HTTP '+r.status);return await r.json()}finally{clearTimeout(timer)}}

function message(id,type,title,detail){const el=$(id);if(!title){el.className='message';el.innerHTML='';return}el.className='message on '+type;el.innerHTML=`<div class="messageIcon">${type==='bad'?'✕':type==='warn'?'⚠':'✓'}</div><div><b>${esc(title)}</b><small>${esc(detail||'')}</small></div>`}

function selectedNode(){return (otaData.nodes||[]).find(n=>n.mac===$('target').value)}

function parsePackage(file){return new Promise((resolve,reject)=>{const reader=new FileReader();reader.onerror=()=>reject(Error('The selected file could not be read.'));reader.onload=()=>{const b=new Uint8Array(reader.result),v=new DataView(b.buffer);if(b.length<160||v.getUint32(0,true)!==0x3141544f||v.getUint16(4,true)!==1)return reject(Error('This is not a W-Charger .ota package.'));const zero=b.indexOf(0,16),version=new TextDecoder().decode(b.slice(16,zero<16||zero>39?40:zero));resolve({pcb:v.getUint8(6),protocol:v.getUint8(7),size:v.getUint32(8,true),release:v.getUint32(12,true),version,total:file.size})};reader.readAsArrayBuffer(file.slice(0,160))})}

function filesMatchSelection(){
  const cur=Array.from($('file').files||[]);
  return cur.length===selectedFiles.length&&cur.every((f,i)=>f===selectedFiles[i]);
}

function stateDetails(state){
  const states={
    "Waiting for next contact":[0,'The package is staged on the station. The sensor is sleeping and will pull it automatically at its next scheduled contact.',''],
    "Transferring":[1,'The sensor is awake and receiving firmware blocks into its inactive OTA partition.',''],
    "Interrupted; waiting for contact":[1,'The radio session paused. Verified progress is checkpointed on the sensor and resumes at the next contact.','warn'],
    "Battery too low":[1,'The sensor postponed the update to protect flash writes from low battery voltage. Charge or replace its battery.','warn'],
    "Verifying":[2,'All blocks arrived. The sensor is verifying the signed SHA-256 image before selecting it.',''],
    "Waiting for boot confirmation":[3,'The sensor restarted into the new image. Success is recorded only after its self-test and station check-in.',''],
    "Successful":[4,'The sensor reported the target version after a confirmed trial boot.',''],
    "Rejected":[2,'The sensor rejected the package during its own compatibility or integrity check.','bad'],
    "Previous firmware restored":[4,'The new image did not complete its trial boot. The bootloader restored the previous working firmware.','bad'],
    "Cancelled":[0,'The update was cancelled. No further blocks will be sent unless staged again or retried.','warn']
  };
  return states[state]||[0,'Waiting for a current status from the sensor.','warn'];
}

function updatePreflight(){
  const target=$('target').value,isFleet=target==='fleet',nodes=otaData.nodes||[];
  const validSel=selectedPackages.length>0&&filesMatchSelection();
  if(!validSel&&selectedPackages.length){selectedPackages=[];selectedFiles=[]}
  message('preflightMessage','','','');
  $('compatibilityValue').textContent='Not checked';
  let okay=Boolean(validSel&&otaData.available);
  if(isFleet){
    const v3=nodes.filter(n=>n.pcb===3),v4=nodes.filter(n=>n.pcb===4);
    const parts=[];
    if(v3.length)parts.push(`${v3.length} V3 (${[...new Set(v3.map(n=>n.version))].join('/')})`);
    if(v4.length)parts.push(`${v4.length} V4 (${[...new Set(v4.map(n=>n.version))].join('/')})`);
    $('installedValue').textContent=parts.length?parts.join(' · '):'No OTA sensors reported yet';
    $('packageValue').textContent=validSel?selectedPackages.map(p=>`${p.info.version} · PCB V${p.info.pcb}`).join(' + '):'Select V3 and/or V4 file(s)';
    if(!validSel){okay=false}
    else{
      let totalEligible=0,details=[],blockedReason='';
      for(const {info} of selectedPackages){
        if(info.protocol!==5){$('compatibilityValue').textContent='Wrong protocol';message('preflightMessage','bad','Incompatible package','The package uses an unsupported firmware protocol.');okay=false;blockedReason='proto';break}
        if(info.pcb!==3&&info.pcb!==4){$('compatibilityValue').textContent='Unsupported board';message('preflightMessage','bad','Unsupported board',`PCB V${info.pcb} is not supported.`);okay=false;blockedReason='pcb';break}
        const matching=nodes.filter(n=>n.pcb===info.pcb);
        const eligible=matching.filter(n=>info.release>n.release);
        totalEligible+=eligible.length;
        if(matching.length>0&&eligible.length===0){
          $('compatibilityValue').textContent='No newer version';
          message('preflightMessage','warn','No newer version for PCB V'+info.pcb,`All reported PCB V${info.pcb} sensors already run ${matching[0].version} or newer (package: ${info.version}).`);
          okay=false;blockedReason='ver';break;
        }
        if(eligible.length>0)details.push(`${eligible.length} PCB V${info.pcb} sensor${eligible.length>1?'s':''} → ${info.version}`);
        else details.push(`PCB V${info.pcb} (${info.version}) staged for future sensors`);
      }
      if(!blockedReason){
        if(!otaData.dualSlot&&totalEligible===0){
          $('compatibilityValue').textContent='Wrong board';
          message('preflightMessage','bad','No matching sensor','No reported sensor matches this package.');
          okay=false;
        }else{
          $('compatibilityValue').textContent='Compatible';
          message('preflightMessage','info',selectedPackages.length>1?'Ready to stage V3 + V4 fleet update':'Ready for automatic rollout',details.join(' · ')+'. Sensors pull blocks automatically at their next contact.');
        }
      }
    }
  }else{
    const node=selectedNode();
    $('installedValue').textContent=node?`${node.version} · PCB V${node.pcb}`:'—';
    $('packageValue').textContent=validSel?selectedPackages.map(p=>`${p.info.version} · PCB V${p.info.pcb}`).join(' + '):'Select a file';
    if(!node){$('compatibilityValue').textContent='Sensor unavailable';okay=false}
    else if(validSel){
      if(selectedPackages.length>1){
        $('compatibilityValue').textContent='Multiple files';
        message('preflightMessage','warn','Switch to automatic fleet mode','Select "All matching V3 & V4 sensors" to stage both PCB V3 and PCB V4 packages together.');
        okay=false;
      }else{
        const pkg=selectedPackages[0].info;
        if(pkg.pcb!==node.pcb){$('compatibilityValue').textContent='Wrong board';message('preflightMessage','bad','Board mismatch',`This sensor is PCB V${node.pcb}; the package is for PCB V${pkg.pcb}.`);okay=false}
        else if(pkg.protocol!==5){$('compatibilityValue').textContent='Wrong protocol';message('preflightMessage','bad','Incompatible package','The package uses an unsupported firmware protocol.');okay=false}
        else if(pkg.release<=node.release){$('compatibilityValue').textContent='No newer version';message('preflightMessage','warn','This is not an update',`The sensor already runs ${node.version}. The selected package contains ${pkg.version}. Build and select a newer release.`);okay=false}
        else{$('compatibilityValue').textContent='Compatible';message('preflightMessage','info','Ready to schedule',`The sensor will update from ${node.version} to ${pkg.version} at its next contact.`)}
      }
    }
  }
  $('submit').disabled=!okay||busy;
  $('submit').textContent=selectedPackages.length>1?'Upload & stage V3 + V4 packages':(isFleet?'Upload & stage automatic update':'Upload and schedule');
  $('target').disabled=busy;
  $('file').disabled=busy;
}

function renderSlots(ota){
  const pkgs=ota.packages;
  $('slotsCard').hidden=!(Array.isArray(pkgs)&&pkgs.length);
  if($('slotsCard').hidden)return;
  const sig=JSON.stringify(pkgs);
  if(sig===slotsSig)return;
  slotsSig=sig;
  $('slotsGrid').innerHTML=pkgs.map(p=>{
    if(!p.staged){
      return `<div class="slotCard"><div class="slotHead"><b>PCB V${esc(p.pcb)} slot</b><span class="chip mutedChip">Empty</span></div><div class="muted">No firmware staged. Slot capacity: ${fmtKb(p.slotCapacity||0)} compressed.</div></div>`;
    }
    const total=Number(p.eligible||0),done=Number(p.updated||0),pct=total?Math.min(100,Math.round(done*100/total)):0;
    const saved=p.size&&p.compressedSize&&p.compressedSize<p.size?Math.round((1-p.compressedSize/p.size)*100):0;
    const modeLabel=p.mode==='single'?('Single sensor · '+(statusData.sensors?.find(s=>s.mac===p.targetMac)?.name||p.targetMac)):'Auto fleet';
    const statusChip=!p.active?'<span class="chip warn">Cancelled</span>':(p.transferring?'<span class="chip">Transferring</span>':(total>0&&done>=total?'<span class="chip">All updated</span>':'<span class="chip">Active</span>'));
    return `<div class="slotCard"><div class="slotHead"><b>PCB V${esc(p.pcb)} · ${esc(p.version)}</b>${statusChip}</div><div class="slotMeta"><span class="chip mutedChip">${esc(modeLabel)}</span><span>${fmtKb(p.compressedSize||p.size)} stored${saved>0?` (${saved}% smaller)`:''}</span></div><div class="progressTrack" role="progressbar" aria-label="PCB V${esc(p.pcb)} rollout progress" aria-valuemin="0" aria-valuemax="100" aria-valuenow="${pct}"><i style="width:${pct}%"></i></div><div class="slotActions"><span class="muted">${total?`${done}/${total} updated${p.pending?` · ${p.pending} waiting`:''}${p.failed?` · ${p.failed} attention`:''}`:'Waiting for matching PCB V'+esc(p.pcb)+' sensors'}</span>${p.active?`<button class="btn danger sm cancelSlot" type="button" data-pcb="${esc(p.pcb)}">Cancel V${esc(p.pcb)}</button>`:''}</div></div>`;
  }).join('');
}

function renderJob(ota){
  $('job').hidden=!ota.mac;
  if(!ota.mac)return;
  const pct=ota.total?Math.min(100,Math.round(ota.bytes*100/ota.total)):0,detail=stateDetails(ota.state);
  const sensor=statusData.sensors?.find(n=>n.mac===ota.mac);
  $('jobTitle').textContent=`${sensor?.name||ota.mac} → ${ota.targetVersion}`;
  $('stateBadge').textContent=ota.state;
  $('stateBadge').className='stateBadge '+detail[2];
  $('percent').textContent=pct+'%';
  $('progress').style.width=pct+'%';
  $('progress').parentElement.setAttribute('aria-valuenow',pct);
  $('bytes').textContent=`${Number(ota.bytes||0).toLocaleString()} of ${Number(ota.total||0).toLocaleString()} bytes received`;
  $('jobReason').textContent=ota.reason||detail[1];
  if(ota.state==='Waiting for next contact'&&Number(sensor?.sleepSeconds)>0){
    $('jobReason').textContent+=` Configured report interval: ${sensor.sleepSeconds} seconds. A deep-sleeping sensor cannot be woken by the station over radio.`;
  }
  document.querySelectorAll('.stage').forEach((el,i)=>{el.className='stage'+(i<detail[0]?' done':i===detail[0]?' active':'')});
  if(detail[2]==='bad')document.querySelectorAll('.stage')[detail[0]].className='stage failed';
  const anyActive=Array.isArray(ota.packages)?ota.packages.some(p=>p.staged&&p.active):!['Successful','Cancelled','Previous firmware restored'].includes(ota.state);
  $('cancel').hidden=!anyActive;
  $('cancel').textContent=Array.isArray(ota.packages)&&ota.packages.filter(p=>p.staged&&p.active).length>1?'Cancel all staged updates':'Cancel pending update';
}

async function refresh(initialOta=null,initialStatus=null){
  if(busy||refreshActive||document.hidden)return;
  refreshActive=true;
  try{
    const needStatus=!lastSensorStatus||Date.now()-lastSensorStatus>=15000;
    const otaPromise=initialOta?Promise.resolve(initialOta):json('/api/ota');
    const statusPromise=needStatus?(initialStatus?Promise.resolve(initialStatus):json('/api/status')):null;
    otaData=await otaPromise;
    if(statusPromise){statusData=await statusPromise;lastSensorStatus=Date.now()}
    message('statusMessage','','','');
    const stagedCount=(otaData.packages||[]).filter(p=>p.staged&&p.active).length;
    $('otaReady').textContent=!otaData.available?'Update storage unavailable':(stagedCount?`${stagedCount} slot${stagedCount>1?'s':''} active`:(otaData.dualSlot?'Dual V3 + V4 staging ready':'Update service ready'));
    const configured=(statusData.sensors||[]).filter(n=>n.provisioned),byMac=new Map((otaData.nodes||[]).map(n=>[n.mac,n]));
    const nextNodesSig=JSON.stringify(configured.map(n=>{const v=byMac.get(n.mac);return [n.mac,n.name,v?.pcb??n.pcbVersion,v?.version??'',v?.state??'',v?.bytes??0,v?.total??0,v?.retryable??false,v?.targetVersion??'']}));
    if(nextNodesSig!==nodesSig){
      nodesSig=nextNodesSig;
      $('nodes').innerHTML=configured.length?configured.map(n=>{
        const v=byMac.get(n.mac);
        let statusHtml='<span class="stateBadge idle">Idle</span>';
        if(!v){statusHtml='<span class="muted">USB base required</span>'}
        else if(v.state){
          const d=stateDetails(v.state),pct=v.total&&v.state==='Transferring'?` ${Math.min(100,Math.round(v.bytes*100/v.total))}%`:'';
          statusHtml=`<span class="stateBadge ${d[2]}">${esc(v.state)}${pct}</span>${v.targetVersion&&v.state!=='Successful'?`<div class="sensorMac">→ ${esc(v.targetVersion)}</div>`:''}`;
        }
        const actions=[];
        if(v?.retryable)actions.push(`<button class="retryNode" type="button" value="${esc(n.mac)}">Retry</button>`);
        if(v)actions.push(`<button class="pickNode" type="button" value="${esc(n.mac)}">Select</button>`);
        return `<tr><td><div class="sensorName">${esc(n.name)}</div><div class="sensorMac">${esc(n.mac)}</div></td><td>PCB V${esc(v?.pcb??n.pcbVersion)}</td><td><span class="versionBadge ${v?'':'legacy'}">${esc(v?.version??'USB base required')}</span></td><td>${statusHtml}</td><td>${actions.length?'<div class="actionGroup">'+actions.join('')+'</div>':'USB only'}</td></tr>`;
      }).join(''):'<tr><td colspan="5" class="empty">No configured sensors found.</td></tr>';
    }
    if(!busy&&document.activeElement!==$('target')){
      const currentVal=$('target').value;
      if(currentVal)selection=currentVal;
      else if(!selection&&otaData.dualSlot)selection='fleet';
      const capable=configured.filter(n=>byMac.has(n.mac));
      const nextTargetSig=JSON.stringify([Boolean(otaData.dualSlot),selection,capable.map(n=>[n.mac,n.name,byMac.get(n.mac).pcb,byMac.get(n.mac).version])]);
      if(nextTargetSig!==targetSig){
        targetSig=nextTargetSig;
        const opts=[];
        if(otaData.dualSlot){
          opts.push(`<option value="fleet" ${selection==='fleet'?'selected':''}>All matching V3 &amp; V4 sensors (Automatic)</option>`);
        }
        for(const n of capable){
          const v=byMac.get(n.mac);
          opts.push(`<option value="${esc(n.mac)}" ${n.mac===selection?'selected':''}>${esc(n.name)} · PCB V${v.pcb} · ${esc(v.version)}</option>`);
        }
        $('target').innerHTML=opts.length?opts.join(''):'<option value="">No OTA-capable sensor available</option>';
      }
    }
    renderSlots(otaData);
    renderJob(otaData);
    updatePreflight();
    if(!otaData.available)message('uploadMessage','bad','Update storage unavailable','Install the new station base image by USB to add the OTA staging partition.');
  }catch(e){
    message('statusMessage','warn','Status temporarily unavailable','The last displayed progress may be stale. Retrying automatically; this does not mean the sensor update failed.');
  }finally{refreshActive=false}
}

async function handleFileSelection(filesList){
  const request=++packageRequest,files=Array.from(filesList||[]);
  selectedPackages=[];selectedFiles=[];updatePreflight();
  if(!files.length)return;
  if(files.length>2){
    message('preflightMessage','bad','Too many files','Select at most two .ota files (one for PCB V3 and one for PCB V4).');
    return;
  }
  try{
    const parsedList=await Promise.all(files.map(f=>parsePackage(f).then(info=>({file:f,info}))));
    const current=Array.from($('file').files||[]);
    if(request!==packageRequest||current.length!==files.length||current.some((f,i)=>f!==files[i]))return;
    const seenPcb=new Set();
    for(const {info} of parsedList){
      if(!info.size||info.size>0x140000||info.total!==info.size+160)throw Error('The package is incomplete, too large, or contains unexpected data.');
      if(seenPcb.has(info.pcb))throw Error(`Two PCB V${info.pcb} packages were selected. Choose at most one V3 and one V4 file.`);
      seenPcb.add(info.pcb);
    }
    parsedList.sort((a,b)=>a.info.pcb-b.info.pcb);
    selectedPackages=parsedList;
    selectedFiles=files;
    updatePreflight();
  }catch(e){
    const current=Array.from($('file').files||[]);
    if(request!==packageRequest||current.length!==files.length||current.some((f,i)=>f!==files[i]))return;
    selectedPackages=[];selectedFiles=[];updatePreflight();
    message('preflightMessage','bad','Package could not be checked',e.message);
  }
}

async function cancelUpdate(pcb){
  if(cancelActive||busy)return;
  cancelActive=true;$('cancel').disabled=true;
  const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),10000);
  try{
    const params=new URLSearchParams({csrf});
    if(pcb)params.set('pcb',String(pcb));
    const r=await fetch('/api/ota/cancel',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:params,signal:controller.signal});
    if(r.status===401){location.replace('/login');return}
    let j={};try{j=await r.json()}catch(_){}
    if(!r.ok||!j.success)throw Error(j.message||('Cancellation failed (HTTP '+r.status+')'));
    message('uploadMessage','warn',pcb?`PCB V${pcb} update cancelled`:'Update cancelled',j.message);
    slotsSig='';await refresh();
  }catch(e){
    message('uploadMessage','bad','Could not cancel update',e.name==='AbortError'?'Cancellation timed out. Refresh status before retrying.':e.message);
  }finally{clearTimeout(timer);cancelActive=false;$('cancel').disabled=false}
}

async function retryNodeUpdate(mac){
  if(busy)return;
  const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),10000);
  try{
    const r=await fetch('/api/ota/retry',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({csrf,mac}),signal:controller.signal});
    if(r.status===401){location.replace('/login');return}
    let j={};try{j=await r.json()}catch(_){}
    if(!r.ok||!j.success)throw Error(j.message||('Retry failed (HTTP '+r.status+')'));
    message('uploadMessage','info','Retry queued',j.message);
    nodesSig='';slotsSig='';await refresh();
  }catch(e){
    message('uploadMessage','bad','Could not queue retry',e.message);
  }finally{clearTimeout(timer)}
}

$('nodes').onclick=e=>{
  if(e.target.matches('.pickNode')){$('target').value=e.target.value;$('target').onchange();$('target').scrollIntoView({block:'center'});$('target').focus()}
  else if(e.target.matches('.retryNode')){retryNodeUpdate(e.target.value)}
};
$('slotsGrid').onclick=e=>{if(e.target.matches('.cancelSlot'))cancelUpdate(Number(e.target.dataset.pcb)||0)};
$('target').onchange=()=>{selection=$('target').value;updatePreflight()};
$('file').onchange=()=>handleFileSelection($('file').files);
['dragenter','dragover'].forEach(ev=>$('file').addEventListener(ev,e=>{e.preventDefault();$('file').classList.add('dropReady')}));
['dragleave','drop'].forEach(ev=>$('file').addEventListener(ev,e=>{e.preventDefault();$('file').classList.remove('dropReady')}));
$('file').addEventListener('drop',e=>{if(e.dataTransfer?.files?.length){try{const dt=new DataTransfer();Array.from(e.dataTransfer.files).slice(0,2).forEach(f=>dt.items.add(f));$('file').files=dt.files}catch(_){}handleFileSelection($('file').files)}});

$('upload').onsubmit=async e=>{
  e.preventDefault();updatePreflight();if($('submit').disabled)return;
  busy=true;updatePreflight();
  const list=selectedPackages.slice(),target=$('target').value;
  const uploaded=[];
  try{
    for(let i=0;i<list.length;++i){
      const {file,info}=list[i];
      message('uploadMessage','info',`Staging PCB V${info.pcb} (${i+1}/${list.length})`,`Compressing and verifying ${info.version} on the station. Keep this page open until confirmation.`);
      const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),90000);
      try{
        const data=new FormData();data.append('firmware',file);
        const r=await fetch('/api/ota/upload?'+new URLSearchParams({csrf,mac:target}),{method:'POST',body:data,signal:controller.signal});
        if(r.status===401){location.replace('/login');return}
        let result={};try{result=await r.json()}catch(_){}
        if(!r.ok||!result.success)throw Error(`PCB V${info.pcb}: `+(result.message||('Upload failed (HTTP '+r.status+')')));
        uploaded.push(`PCB V${info.pcb} (${info.version})`);
      }finally{clearTimeout(timer)}
    }
    message('uploadMessage','info',uploaded.length>1?'V3 + V4 firmware staged':'Update staged',`${uploaded.join(' and ')} verified in station flash. Matching sensors update automatically at next contact.`);
    $('file').value='';selectedPackages=[];selectedFiles=[];slotsSig='';nodesSig='';
  }catch(err){
    const partial=uploaded.length?` Already staged: ${uploaded.join(', ')}.`:'';
    message('uploadMessage','bad','Update was not fully staged',(err.name==='AbortError'?'The upload timed out before the station confirmed staging. Refresh status before retrying.':err.message)+partial);
  }finally{busy=false;await refresh()}
};

$('cancel').onclick=()=>cancelUpdate(0);
$('logoutLink').onclick=async()=>{try{await fetch('/logout',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({csrf})})}finally{location.replace('/login')}};
let pollTimer=0;
async function initOtaPage(){
  try{
    const configReq=json('/api/config'),otaReq=json('/api/ota').then(v=>({v}),e=>({e})),statusReq=json('/api/status').then(v=>({v}),e=>({e}));
    const config=await configReq;csrf=config.csrfToken;$('logoutLink').hidden=!config.adminPasswordSet;
    message('uploadMessage','','','');
    await refresh(otaReq.then(r=>{if(r.e)throw r.e;return r.v}),statusReq.then(r=>{if(r.e)throw r.e;return r.v}));
    if(!pollTimer){pollTimer=setInterval(()=>refresh(),2500);document.addEventListener('visibilitychange',()=>{if(!document.hidden)refresh()})}
  }catch(e){
    message('uploadMessage','bad','Firmware page could not start',e.message+' — retrying automatically');
    setTimeout(initOtaPage,3000);
  }
}
initOtaPage();
</script></body></html>)HTML";
#endif

}

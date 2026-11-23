'use strict';
// Exercise the shipped console functions with deferred real fetch boundaries.
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const source=fs.readFileSync(path.join(__dirname,'../closed_loop_v8/web_console/console.js'),'utf8');
const controls=new Map(),calls=[];let active=0,peak=0;
function element(id){if(!controls.has(id))controls.set(id,{value:'onboard',textContent:'',hidden:false,style:{},setAttribute(){},addEventListener(){},getBoundingClientRect(){return{top:0,bottom:100,width:100,height:100}}});return controls.get(id)}
const context=vm.createContext({console,performance:{now:()=>0},Promise,setTimeout,clearTimeout,setInterval(){},requestAnimationFrame(){},window:{addEventListener(){}},document:{hidden:false,getElementById:element,addEventListener(){}},fetch:(route,options)=>{
 if(route.startsWith('/api/state'))return new Promise(()=>{});
 active++;peak=Math.max(peak,active);let resolve;
 const promise=new Promise(r=>resolve=r);calls.push({route,body:JSON.parse(options.body),finish(ok=true){active--;resolve({ok:ok===true,json:async()=>ok===true?{actor:'G1',sim_time:1,camera:{eye:[0,0,10],target:[0,0,0]},image:'test'}:{error:typeof ok==='string'?ok:'render failed'}})}});return promise;
}});
vm.runInContext(source,context);
vm.runInContext("renderSensor=()=>{};draw=()=>{};setImage=()=>{};state={viewer_available:true};selected='G1'",context);
const tick=()=>new Promise(r=>setImmediate(r));
(async()=>{
 const sensor=vm.runInContext('requestSensor()',context);await tick();
 const camera=vm.runInContext('camera({zoom:.75})',context);await tick();
 assert.equal(calls.length,1,'manual view must wait for active sensor render');
 vm.runInContext('camera({orbit:[.3,0]});camera({orbit:[.2,0]})',context);
 calls[0].finish();await sensor;await tick();
 assert.equal(calls.length,2);assert.equal(calls[1].route,'/api/view');assert.equal(calls[1].body.zoom,.75);
 calls[1].finish(false);await camera;await tick();
 assert.equal(calls.length,3,'a failed render must not poison the next queued control');
 assert.deepEqual(calls[2].body.orbit,[.5,0],'queued gestures must coalesce without loss');
 calls[2].finish();await tick();await tick();
 assert.equal(peak,1,'sensor and view requests must never overlap');
 assert.equal(element('error').textContent,'');assert.equal(vm.runInContext('cameraBusy',context),false);
 const contended=vm.runInContext('camera({zoom:.8})',context);await tick();
 assert.equal(calls[3].body.zoom,.8);
 calls[3].finish('相机正在渲染，请稍候');
 for(let i=0;i<10&&calls.length<5;i++)await new Promise(resolve=>setTimeout(resolve,50));
 assert.equal(calls.length,5,'an explicitly rejected busy view should be retried');
 assert.equal(calls[4].body.zoom,.8,'the retry uses the original relative gesture once');
 calls[4].finish();await contended;await tick();
 assert.equal(calls.length,5);
 assert.equal(peak,1);assert.equal(element('error').textContent,'');
 console.log('PASS: one in-flight render, merged gestures, failure recovery and bounded busy-view retry');
})().catch(error=>{console.error(error);process.exitCode=1});

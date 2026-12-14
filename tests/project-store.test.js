import test from 'node:test';
import assert from 'node:assert/strict';
import {projectStore, restoreProject} from '../src/project-store.js';
import {createDemo, normalizeMechanism, nextId} from '../src/mechanism-model.js';
import {formatNumber} from '../src/format.js';

const project = {
  format:'rod-mechanism-studio',version:1,name:'Hatch',model:createDemo(),
  study:{minAngle:-22,maxAngle:0},physicsMode:'forced',
};

test('project restore accepts legacy models and keeps study and motion settings',()=>{
  const existing=restoreProject(project);
  assert.deepEqual(existing.model,project.model);
  assert.deepEqual(existing.study,project.study);
  assert.equal(existing.physicsMode,'forced');
  const legacy=restoreProject(project.model,'Demo');
  assert.equal(legacy.physicsMode,'real');
  assert.deepEqual(legacy.model,project.model);
  assert.equal(legacy.name,'Demo');
  assert.throws(()=>restoreProject({...project,format:'other'}),/different application/);
  assert.throws(()=>restoreProject({...project,version:2}),/not supported/);
  assert.throws(()=>restoreProject({...project,name:{}}),/must be text/);
});

test('bad draft and checkpoint are protected independently until a deliberate save',()=>{
  const data = new Map([['draft','{bad'],['checkpoint','null']]);
  const store=projectStore(()=>({
    getItem:key=>data.get(key)??null,
    setItem:(key,value)=>data.set(key,value),
  }));
  assert.equal(store.read('empty'),null);
  for(const key of data.keys()) {
    assert.throws(()=>store.read(key));
    assert.equal(store.write(key,project),false);
  }
  assert.equal(data.get('draft'),'{bad');
  assert.equal(data.get('checkpoint'),'null');
  assert.ok(store.write('draft',project,true));
  assert.equal(store.read('draft').name,project.name);
  assert.ok(store.write('draft',{...project,name:'Renamed'}));
  assert.equal(store.read('draft').name,'Renamed');
  assert.equal(store.write('checkpoint',project),false);
});

test('blocked storage and quota failures do not report success',()=>{
  const blocked=projectStore(()=>{throw Error('Storage blocked');});
  assert.throws(()=>blocked.read('draft'));
  assert.equal(blocked.write('draft',project,true),false);
  let quota=true;
  const store=projectStore(()=>({setItem(){if(quota) throw Error('Over quota');}}));
  assert.equal(store.write('draft',project),false);
  quota=false;
  assert.equal(store.write('draft',project),true);
});

test('imports reject ambiguous shapes and still accept numeric strings',()=>{
  const joint={id:'a',kind:'pin'};
  for (const bad of [{x:[]},{y:' '},{mass:false},{name:{}},{id:'  '}])
    assert.throws(()=>normalizeMechanism({joints:[{...joint,...bad}]}));
  const model=normalizeMechanism({joints:[{...joint,x:'1.2'}]});
  assert.equal(model.joints.at(-1).x,1.2);
  assert.equal(nextId([{id:1},{id:'2'}]),3);
  assert.equal(nextId([{id:1},{id:'2'},{id:Number.MAX_SAFE_INTEGER},{id:'9007199254740992'}]),3);
});

test('drawing and inspector formatting preserve precision and missing values',()=>{
  for(const digits of [1,3,0,1]) {
    const expected=(12345.6789).toLocaleString('nl-NL',{maximumFractionDigits:digits});
    assert.equal(formatNumber(12345.6789,digits),expected);
  }
  assert.equal(formatNumber(NaN),'—');
});

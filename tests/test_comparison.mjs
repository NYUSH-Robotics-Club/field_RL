import assert from 'node:assert/strict';
import test from 'node:test';
import {comparePanel} from '../web/comparison.js';

test('control-zone comparison accepts archived and current matches only',async t=>{
  const elements={};
  globalThis.document={getElementById:id=>elements[id]??={}};
  t.after(()=>{delete globalThis.document});
  const state={field:'ul3',profile:'mixed',hasReplay:true};
  const scores={field:state.field,frames:[{t:0,scores:[600,600]}]};
  let replay;
  t.mock.method(globalThis,'fetch',async url=>{
    assert.equal(url,'/api/replay');
    return {ok:true,json:async()=>replay};
  });
  comparePanel({getState:()=>state},path=>path);
  const file=new Blob([JSON.stringify(scores)]);
  for(const version of ['0.4.0','0.5.0','1.1.0','1.2.0','1.3.0']){
    replay={...scores,version};
    await elements.auditFile.onchange({target:{files:[file]}});
    assert.equal(elements.auditOut.disabled,false,version);
    assert.match(elements.auditText.textContent,/控制度不同 0 条/);
  }
  for(replay of [{...scores,version:'0.3.0'},{...scores,version:'1.3.0',free:true}]){
    await elements.auditFile.onchange({target:{files:[file]}});
    assert.equal(elements.auditOut.disabled,true);
  }
});

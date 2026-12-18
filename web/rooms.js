// A room is selected by the document URL. Each tab has a distinct WS identity.
import {modelKey,profileName,seatProfile} from './vehicles.js';

const $=id=>document.getElementById(id);

export function roomLink(origin,room,key){
  const url=new URL('/',origin);
  if(room!=='default')url.searchParams.set('room',room);
  if(key)url.hash='key='+encodeURIComponent(key);
  return url.href;
}

export function mountRooms(api){
  const dialog=$('roomDialog'),button=$('roomBtn'),badge=$('lockBadge');
  const form=$('roomForm'),create=$('createRoom'),message=$('roomMessage');
  const take=$('lockAcquire'),locks=$('lockList'),info=$('lockMessage');
  $('roomName').textContent=api.roomId;
  button.title=api.roomId+' · 房间与调试锁';
  let revision=0,busy=false,full=true,signature,locked=false;

  async function request(path,data,method=data?'POST':'GET'){
    const global=path.startsWith('/api/rooms');
    const url=global?new URL(path,location.origin):new URL(api.roomUrl(path));
    if(global&&api.key)url.searchParams.set('key',api.key);
    const headers={};
    if(data)headers['Content-Type']='application/json';
    if(method!=='GET'&&!global){
      if(!api.online()||!api.getToken())throw Error('请等待房间连接恢复。');
      // Avoid sending a known conflicting edit. The server still arbitrates races.
      if(path==='/api/flash'||path==='/api/flash/rollback'){
        const lease=api.getState()?.debugLocks?.find(item=>item.model_key===data.model_key);
        if(lease&&!mine(lease))
          throw Error(lease.model_key+' 正由 '+lease.debugger_id+' 调试，租约剩余 '+lease.remaining_s+' 秒');
      }
      // The public WS id identifies the holder. Its private proof never
      // goes into a shared link, a navigation URL or persistent storage.
      headers['X-Debugger-Id']=api.getId();
      headers['X-Debugger-Token']=api.getToken();
    }
    const response=await fetch(url,{cache:'no-store',redirect:'error',method,headers,
      signal:AbortSignal.timeout(30000),body:data?JSON.stringify(data):undefined});
    const result=await response.json().catch(()=>null);
    if(!response.ok||!result)throw Error(result?.reason||'房间请求失败 ('+response.status+')');
    return result;
  }

  const join=id=>location.assign(roomLink(location.origin,id,api.key));
  const row=(name,note)=>{
    const item=document.createElement('div'),text=document.createElement('div');
    const title=document.createElement('strong'),detail=document.createElement('small');
    title.textContent=name;detail.textContent=note;
    text.append(title,detail);item.append(text);
    return item;
  };
  function action(item,label,fn){
    const button=document.createElement('button');
    button.textContent=label;button.onclick=fn;item.append(button);
    return button;
  }
  function roomRow(room){
    const current=room.id===api.roomId,s=api.getState();
    const status=room.paused?'已暂停':room.clients?'在线':'空闲';
    const item=row(room.id,[room.field.toUpperCase(),profileName(s,room.profile),room.clients+' 人',status].join(' · '));
    item.dataset.room=room.id;
    if(current)item.className='current';
    else if(room.id!=='default'&&!room.clients){
      const remove=action(item,'关闭',async()=>{
        if(busy||!confirm('关闭空闲房间 '+room.id+'？房内的调参记录会丢失。'))return;
        busy=true;remove.disabled=create.disabled=true;
        try{
          await request('/api/rooms/'+encodeURIComponent(room.id),null,'DELETE');
          message.textContent='已关闭 '+room.id;
        }catch(e){message.textContent=e.message}
        finally{busy=false;refresh()}
      });
      remove.className='remove';
    }
    action(item,current?'当前':'加入',()=>join(room.id)).disabled=current;
    return item;
  }

  async function refresh(){
    const version=++revision;
    try{
      const list=await request('/api/rooms');
      if(version!==revision)return;
      const cap=list.count+'/'+list.max_rooms;
      $('roomCap').textContent=cap;
      $('roomCount').textContent=cap+(list.full?' · 已达上限':'');
      full=list.full;
      create.disabled=busy||full;
      if(dialog.open)$('roomList').replaceChildren(...list.rooms.map(roomRow));
    }catch(e){if(dialog.open&&version===revision)message.textContent=e.message}
  }

  form.onsubmit=async e=>{
    e.preventDefault();
    if(busy||full)return;
    const id=$('newRoom').value.trim(),field=$('newField').value,profile=$('newProfile').value;
    busy=true;create.disabled=true;message.textContent='正在创建房间…';
    try{
      const result=await request('/api/rooms',{...(id?{id}:{}),field,profile});
      join(result.id);
    }catch(e){busy=false;message.textContent=e.message;refresh()}
  };

  const acquire=(model_key,renew=false)=>request('/api/debug-lock/acquire',{model_key,...(renew?{renew:true}:{})});
  async function change(model_key,release=false){
    if(locked)return;
    locked=true;
    try{
      if(release)await request('/api/debug-lock/release',{model_key});
      else await acquire(model_key);
      info.textContent=(release?'已释放 ':'已锁定 ')+model_key;
    }catch(e){info.textContent=e.message}
    finally{locked=false}
  }
  const mine=lock=>lock.debugger_id===api.getId();
  function lockRow(lock){
    const holder=lock.debugger_id+(mine(lock)?'（本页）':'');
    const item=row(lock.model_key,holder+' · '+lock.room+' · ');
    item.querySelector('small').append(document.createElement('span'));
    item.dataset.model=lock.model_key;
    if(mine(lock))action(item,'释放',()=>change(lock.model_key,true));
    return item;
  }
  function update(s){
    const current=seatProfile(s,api.getFocus()),model=current&&modelKey(current);
    const list=s?.debugLocks??[],match=list.find(item=>item.model_key===model);
    badge.hidden=!match;
    if(match){
      const text='调试中 · '+(mine(match)?'本页':match.debugger_id);
      if(badge.textContent!==text)badge.textContent=text;
    }
    if(!dialog.open)return;
    // Keep the active release button focused as lease seconds tick down.
    const next=JSON.stringify([api.getId(),model,list.map(({model_key,debugger_id,room})=>[model_key,debugger_id,room])]);
    if(next!==signature){
      signature=next;
      $('debugIdentity').textContent=api.getId()?'本页 '+api.getId():'未连接';
      locks.replaceChildren(...list.map(lockRow));
      if(!list.length)locks.textContent='暂无占用';
      take.hidden=!model||!!match;
      take.textContent='锁定当前车型 · '+model;
      take.onclick=()=>change(model);
    }
    list.forEach((entry,i)=>{
      const el=locks.children[i].querySelector('span'),label=entry.remaining_s+' 秒';
      if(el.textContent!==label)el.textContent=label;
    });
  }
  button.onclick=badge.onclick=()=>{
    api.menus();api.release();
    message.textContent=info.textContent='';
    const s=api.getState(),options=$('newProfile');
    options.replaceChildren(...(s?.profiles??['sample','heavy']).map(p=>new Option(profileName(s,p),p)));
    options.value='sample';
    signature=null;
    dialog.showModal();
    update(s);refresh();
  };
  // Refresh the directory in the foreground. Lease updates piggyback on
  // room state. A delayed heartbeat may renew, never reclaim a released lock.
  setInterval(()=>{if(api.online()&&!document.hidden&&!busy)refresh()},10000);
  setInterval(()=>{
    for(const lock of api.getState()?.debugLocks??[]){
      if(mine(lock))acquire(lock.model_key,true).catch(e=>{info.textContent=e.message});
    }
  },35000);
  return {update,refresh,request,acquire};
}

(() => {
  const el = id => document.getElementById(id);
  const style=document.createElement('style');
  style.textContent='#keys{display:none!important}#views{top:59px}#field,#seatBtn{white-space:nowrap}#conn,.brand strong,#fullscreen{display:none}#stateLine{display:flex;top:66px;left:10px}#stateLine #host{display:none}#views button{padding-inline:6px}';
  document.head.append(style);
  window.pairInput=(code,down)=>{
    if(down && document.querySelector('dialog[open],.menu:not([hidden]),input:focus,select:focus'))return;
    document.body.dispatchEvent(new KeyboardEvent(down?'keydown':'keyup',{code,bubbles:true,cancelable:true}));
  };
  let wanted=true, prev='';
  setInterval(()=>{
    const busy=!el('banner')?.hidden;
    const info=busy?el('loading')?.textContent:el('seatLabel')?.textContent;
    if(info&&info!==prev){
      window.webkit.messageHandlers.pairStatus.postMessage(info);
      prev=info;
    }
    if(busy){wanted=true;return}
    const rows=[...document.querySelectorAll('#cars .row>button:first-child')];
    if(wanted && rows.length && !el('seatBtn').disabled){
      const row=rows[pairSide ? rows.length/2 : 0];
      if(row&&!row.disabled && row.querySelector('small')?.textContent==='空闲')row.click();
      wanted=false;
    }
  },250);
})();

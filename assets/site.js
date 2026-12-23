(() => {
  const toggle=document.getElementById('nav-toggle');
  const sidebar=document.getElementById('sidebar');
  function close(){sidebar.classList.remove('open');toggle.setAttribute('aria-expanded','false');}
  toggle.addEventListener('click',()=>{
    const open=sidebar.classList.toggle('open');
    toggle.setAttribute('aria-expanded',String(open));
  });
  document.addEventListener('keydown',e=>{if(e.key==='Escape'){close();toggle.focus();}});
  sidebar.addEventListener('click',e=>{if(e.target.closest('a'))close();});
  const box=document.getElementById('search');
  if(!box)return;
  const cards=[...document.querySelectorAll('.example-card')];
  const groups=[...document.querySelectorAll('.example-group')];
  const status=document.getElementById('search-status');
  box.addEventListener('input',()=>{
    const terms=box.value.trim().toLowerCase().split(/\s+/).filter(Boolean);
    let count=0;
    cards.forEach(card=>{
      const show=terms.every(term=>card.dataset.search.toLowerCase().includes(term));
      card.hidden=!show;
      if(show)count++;
    });
    groups.forEach(group=>{group.hidden=!group.querySelector('.example-card:not([hidden])');});
    status.textContent=terms.length?(count===0?'No matching examples.':count+' matching example'+(count===1?'':'s')+'.'):'';
  });
})();

"use strict";
const one = s => document.querySelector(s);
const all = s => [...document.querySelectorAll(s)];
const header = one('header'), navLinks = all('nav a'), menu = one('#menuBtn');
const hero = one('.hero'), motion = one('#motion'), scenes = all('.scene');
const bars = all('.bars button'), enlarge = one('#enlarge');
const dialog = one('dialog'), player = one('#player');
const reduce = matchMedia('(prefers-reduced-motion: reduce)');
let index = 0, autoplay = !reduce.matches, showing = true;
const changeIcon = (b, name) => b.querySelector('use').setAttribute('href','#'+name);
const updateHeader = () => {
  header.classList.toggle('solid', hero.getBoundingClientRect().bottom < 68);
  let current = navLinks.filter(a => one(a.hash).getBoundingClientRect().top <= 100).pop() || navLinks[0];
  if(innerHeight + scrollY >= document.documentElement.scrollHeight - 3) current = navLinks.at(-1);
  navLinks.forEach(a => {
    if(a === current) a.setAttribute('aria-current','location');
    else a.removeAttribute('aria-current');
  });
};
function toggleMenu(open){
  header.classList.toggle('open',open);
  menu.setAttribute('aria-expanded',String(open));
  changeIcon(menu,open?'close':'menu');
}
menu.onclick = () => toggleMenu(!header.classList.contains('open'));
document.addEventListener('click',e=>{if(!menu.contains(e.target)) toggleMenu(false)});
document.addEventListener('keydown',e=>{if(e.key==='Escape')toggleMenu(false)});
addEventListener('scroll',updateHeader,{passive:true});
addEventListener('resize',updateHeader);
updateHeader();

function controls(video,button,title){
  const render = () => {
    changeIcon(button,video.paused?'play':'pause');
    button.setAttribute('aria-label',(video.paused?'Play ':'Pause ')+title);
  };
  ['play','pause','ended'].forEach(e=>video.addEventListener(e,render));
  render();
}
const play = v => v.play().catch(()=>{});
function refreshReel(){
  const v = scenes[index];
  if(autoplay && showing && !document.hidden && !dialog.open) play(v);
  else v.pause();
}
function scene(n){
  index=n;
  scenes.forEach((v,i)=>{
    v.classList.toggle('active',i===n);
    if(i!==n) v.pause();
    bars[i].querySelector('span').style.setProperty('--p',i<n?'100%':'0%');
    bars[i].setAttribute('aria-pressed',String(i===n));
  });
  const v=scenes[n];
  if(v.readyState) v.currentTime=0;
  enlarge.dataset.movie='scene'+(n+1);
  enlarge.dataset.title=bars[n].getAttribute('aria-label').split(' · ')[1];
  refreshReel();
}
scenes.forEach((v,i)=>{
  v.muted=true;
  bars[i].onclick=()=>scene(i);
  v.onended=()=>{if(i===index && autoplay)scene((index+1)%scenes.length)};
  v.ontimeupdate=()=>{
    if(i===index && v.duration) bars[i].querySelector('span').style.setProperty('--p',(100*v.currentTime/v.duration)+'%');
  };
  ['play','pause'].forEach(e=>v.addEventListener(e,()=>{
    if(i!==index) return;
    changeIcon(motion,v.paused?'play':'pause');
    motion.setAttribute('aria-label',(v.paused?'Play':'Pause')+' background video');
  }));
});
motion.onclick=()=>{autoplay=scenes[index].paused;refreshReel()};
new IntersectionObserver(([entry])=>{showing=entry.isIntersecting;refreshReel()}).observe(hero);
scene(0);

const demos=all('.shot video');
const visible=new Set(), stopped=new Set(reduce.matches?demos:[]);
function refreshDemo(v){
  if(visible.has(v)&&!stopped.has(v)&&!document.hidden&&!dialog.open) play(v);
  else v.pause();
}
const observer=new IntersectionObserver(entries=>{
  for(const e of entries){
    if(e.isIntersecting)visible.add(e.target);
    else visible.delete(e.target);
    refreshDemo(e.target);
  }
},{threshold:.12});
demos.forEach(v=>{
  v.muted=true;
  const btn=v.parentElement.querySelector('.toggle');
  controls(v,btn,v.closest('figure').querySelector('h4').textContent);
  btn.onclick=()=>{
    if(v.paused){stopped.delete(v);play(v)}
    else{stopped.add(v);v.pause()}
  };
  observer.observe(v);
});
function refresh(){
  refreshReel();
  demos.forEach(refreshDemo);
}
document.addEventListener('visibilitychange',refresh);
reduce.onchange=e=>{
  if(e.matches){autoplay=false;demos.forEach(v=>stopped.add(v));refresh()}
};
all('[data-movie]').forEach(btn=>{
  btn.onclick=()=>{
    const name=btn.dataset.movie, full=name==='hrc';
    one('#movieTitle').textContent=btn.dataset.title;
    one('.chapters').hidden=!full;
    player.poster=''+(full?'scene1':name)+'.jpg';
    player.src=''+name+'.mp4';
    player.loop=!full;
    dialog.showModal();
    refresh();
    play(player);
  };
});
one('.dialogbar button').onclick=()=>dialog.close();
dialog.onclick=e=>{if(e.target===dialog) dialog.close()};
dialog.onclose=()=>{
  player.pause();
  player.removeAttribute('src');
  player.load();
  refresh();
};
all('[data-time]').forEach(b=>b.onclick=()=>{player.currentTime=Number(b.dataset.time);play(player)});
let reset;
one('#copyBtn').onclick=async()=>{
  const code=one('code'), label=one('#copyBtn span');
  try{
    await navigator.clipboard.writeText(code.textContent);
    label.textContent='Copied';
  }catch{
    const r=document.createRange();
    r.selectNodeContents(code);
    getSelection().removeAllRanges();
    getSelection().addRange(r);
    if(document.execCommand('copy')){label.textContent='Copied';getSelection().removeAllRanges()}
    else label.textContent='Text selected';
  }
  clearTimeout(reset);
  reset=setTimeout(()=>label.textContent='Copy',2200);
};

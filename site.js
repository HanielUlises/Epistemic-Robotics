/* The scripts every page shares: the menu bar, the table of contents, the copy buttons and the drawer. */
/* The menu as a bar: one panel open at a time, shut by Escape, by a click
   outside it, or when the focus leaves it. On a phone the drawer script
   below is in charge, and none of this applies. */
(function(){
  var menu = document.querySelector('.nav-menu');
  if(!menu) return;
  var phone = window.matchMedia('(max-width:720px)');
  var tops = Array.prototype.slice.call(menu.querySelectorAll('.nav-panel > .nav-folder'));
  function shut(but){ tops.forEach(function(f){ if(f !== but) f.open = false; }); }
  tops.forEach(function(f){
    f.addEventListener('toggle', function(){
      if(phone.matches || !f.open) return;
      shut(f);
      f.querySelectorAll('.nav-folder').forEach(function(g){ g.open = true; });
    });
  });
  document.addEventListener('click', function(e){
    if(!phone.matches && !menu.contains(e.target)) shut();
  });
  menu.addEventListener('focusout', function(e){
    if(!phone.matches && e.relatedTarget && !menu.contains(e.relatedTarget)) shut();
  });
  document.addEventListener('keydown', function(e){
    if(phone.matches || e.key !== 'Escape') return;
    var f = tops.filter(function(t){ return t.open; })[0];
    if(f){ f.open = false; f.querySelector('summary').focus(); }
  });
})();

/* The table of contents: marks the section being read, starts shut on a
   narrow screen. For printing, the folded runs open. */
(function(){
  var toc = document.querySelector('.toc');
  if(!toc) return;
  var box = toc.querySelector('details'), narrow = window.matchMedia('(max-width:1000px)');
  function fit(){ box.open = !narrow.matches; }
  fit(); narrow.addEventListener('change', fit);
  var links = Array.prototype.slice.call(toc.querySelectorAll('a'));
  var marks = links.map(function(a){ return document.querySelector(a.getAttribute('href')); });
  var due = false;
  function mark(){
    due = false;
    var now = -1, end = window.innerHeight + window.scrollY >= document.documentElement.scrollHeight - 4;
    marks.forEach(function(m, i){ if(m && !m.hidden && m.getBoundingClientRect().top < 160) now = i; });
    if(end) now = links.length - 1;
    links.forEach(function(a, i){
      if(i === now) a.setAttribute('aria-current', 'location'); else a.removeAttribute('aria-current');
    });
  }
  window.addEventListener('scroll', function(){ if(!due){ due = true; requestAnimationFrame(mark); } }, {passive:true});
  mark();
  window.addEventListener('beforeprint', function(){
    document.querySelectorAll('.dfolder').forEach(function(d){ d.open = true; });
  });
})();

/* A copy button on every code block. The button is added here so the markup
   stays free of it, and a page that fails to load this still shows the code. */
(function(){
  var blocks = document.querySelectorAll('pre.code, pre > code');
  Array.prototype.forEach.call(blocks, function(node){
    var pre = node.tagName === 'PRE' ? node : node.parentNode;
    if (pre.parentNode.classList.contains('codewrap')) return;

    var wrap = document.createElement('div');
    wrap.className = 'codewrap';
    pre.parentNode.insertBefore(wrap, pre);
    wrap.appendChild(pre);

    var btn = document.createElement('button');
    btn.type = 'button';
    btn.className = 'copybtn';
    btn.textContent = 'Copy';
    btn.setAttribute('aria-label', 'Copy this code');
    wrap.appendChild(btn);

    btn.addEventListener('click', function(){
      var text = pre.innerText.replace(/\s+$/, '');
      var done = function(){
        btn.textContent = 'Copied';
        btn.classList.add('done');
        setTimeout(function(){
          btn.textContent = 'Copy';
          btn.classList.remove('done');
        }, 1400);
      };
      if (navigator.clipboard && navigator.clipboard.writeText) {
        navigator.clipboard.writeText(text).then(done, function(){ fallback(text, done); });
      } else {
        fallback(text, done);
      }
    });
  });

  function fallback(text, done){
    var ta = document.createElement('textarea');
    ta.value = text;
    ta.setAttribute('readonly', '');
    ta.style.cssText = 'position:absolute;left:-9999px';
    document.body.appendChild(ta);
    ta.select();
    try { document.execCommand('copy'); done(); } catch (e) {}
    document.body.removeChild(ta);
  }
})();

/* The drawer. On a phone the panel is a fixed sheet and the body class slides
   it in; on a wide screen none of this applies and the <details> behaves as
   it always did. */
(function(){
  var menu = document.querySelector('.nav-menu');
  if(!menu) return;
  var burger = document.querySelector('.nav-burger');
  var scrim  = document.querySelector('.nav-scrim');
  if(!burger || !scrim) return;

  var phone = window.matchMedia('(max-width:720px)');


  /* Opening the drawer shows the top level only: Pages, Domains,
     Demonstrations, Execution, Reports. Every folder, at every depth, starts
     shut, so the panel reads as a short list of destinations instead of
     the whole site poured out at once -- each one is a tap away. */
  function levelOne(){
    if(!phone.matches) return;
    var all = menu.querySelectorAll('.nav-panel .nav-folder');
    Array.prototype.forEach.call(all, function(f){ f.open = false; });
  }

  function open(state){
    document.body.classList.toggle('drawer-open', state);
    burger.setAttribute('aria-expanded', state ? 'true' : 'false');
    if(phone.matches) menu.open = true;   // the sheet is its own container
    if(state) levelOne();
    if(state) menu.querySelector('.nav-panel a').focus({preventScroll:true});
  }

  burger.addEventListener('click', function(){
    open(!document.body.classList.contains('drawer-open'));
  });
  scrim.addEventListener('click', function(){ open(false); });
  document.addEventListener('keydown', function(e){
    if(e.key === 'Escape' && document.body.classList.contains('drawer-open')){
      open(false); burger.focus();
    }
  });
  /* Following a link should leave the drawer shut behind you. */
  menu.addEventListener('click', function(e){
    if(e.target.closest('a')) open(false);
  });
  phone.addEventListener('change', function(){
    open(false);
    menu.open = true;   // on a wide screen it is the bar, which stays
  });
  if(phone.matches) menu.open = true;
})();

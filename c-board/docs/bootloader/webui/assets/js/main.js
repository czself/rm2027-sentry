/* ==========================================================================
   main.js — navigation, TOC, progress, copy, QA, reveal
   ========================================================================== */
(function () {
  'use strict';

  document.documentElement.classList.add('js');

  initNav();
  initMobileMenu();
  initReveal();
  initCopy();
  initToc();
  initProgress();
  initBackTop();

  /* ===== Nav shadow on scroll ===== */
  function initNav() {
    var nav = document.querySelector('.nav');
    if (!nav) return;
    var update = function () {
      nav.classList.toggle('scrolled', window.scrollY > 8);
    };
    update();
    window.addEventListener('scroll', update, { passive: true });
  }

  /* ===== Mobile menu ===== */
  function initMobileMenu() {
    var nav = document.querySelector('.nav');
    var toggle = document.querySelector('.nav-toggle');
    var menu = document.querySelector('.nav-menu');
    if (!nav || !toggle || !menu) return;

    var close = function () {
      menu.classList.remove('open');
      toggle.setAttribute('aria-expanded', 'false');
      toggle.setAttribute('aria-label', '展开导航');
    };

    toggle.addEventListener('click', function () {
      var open = menu.classList.toggle('open');
      toggle.setAttribute('aria-expanded', open ? 'true' : 'false');
      toggle.setAttribute('aria-label', open ? '收起导航' : '展开导航');
    });

    menu.addEventListener('click', function (event) {
      if (event.target.closest('a')) close();
    });

    document.addEventListener('click', function (event) {
      if (!nav.contains(event.target)) close();
    });

    document.addEventListener('keydown', function (event) {
      if (event.key === 'Escape') close();
    });
  }

  /* ===== Reveal on scroll ===== */
  function initReveal() {
    var items = document.querySelectorAll('.reveal');
    if (!items.length) return;

    if (!('IntersectionObserver' in window)) {
      items.forEach(function (item) { item.classList.add('revealed'); });
      return;
    }

    var observer = new IntersectionObserver(function (entries) {
      entries.forEach(function (entry) {
        if (entry.isIntersecting) {
          entry.target.classList.add('revealed');
          observer.unobserve(entry.target);
        }
      });
    }, { rootMargin: '0px 0px -8% 0px', threshold: 0.06 });

    items.forEach(function (item) { observer.observe(item); });
  }

  /* ===== Copy code blocks ===== */
  function initCopy() {
    document.querySelectorAll('.code-copy').forEach(function (button) {
      button.addEventListener('click', function () {
        var block = button.closest('.code-block');
        var code = block ? block.querySelector('code') : null;
        if (!code) return;
        var text = code.textContent;
        var done = function () {
          var original = button.textContent;
          button.textContent = '已复制';
          window.setTimeout(function () { button.textContent = original; }, 1400);
        };
        if (navigator.clipboard && navigator.clipboard.writeText) {
          navigator.clipboard.writeText(text).then(done, fallback);
        } else {
          fallback();
        }

        function fallback() {
          var area = document.createElement('textarea');
          area.value = text;
          area.setAttribute('readonly', '');
          area.style.position = 'fixed';
          area.style.opacity = '0';
          document.body.appendChild(area);
          area.select();
          try { document.execCommand('copy'); done(); } catch (err) { /* ignore */ }
          document.body.removeChild(area);
        }
      });
    });
  }

  /* ===== TOC active state ===== */
  function initToc() {
    var links = Array.prototype.slice.call(document.querySelectorAll('.toc-link'));
    if (!links.length) return;

    var targets = links.map(function (link) {
      var id = link.getAttribute('href').slice(1);
      return document.getElementById(id);
    }).filter(Boolean);

    if (!targets.length) return;

    var setActive = function (id) {
      links.forEach(function (link) {
        link.classList.toggle('active', link.getAttribute('href') === '#' + id);
      });
    };

    if ('IntersectionObserver' in window) {
      var visible = new Map();
      var observer = new IntersectionObserver(function (entries) {
        entries.forEach(function (entry) {
          if (entry.isIntersecting) visible.set(entry.target.id, entry.boundingClientRect.top);
          else visible.delete(entry.target.id);
        });
        if (!visible.size) return;
        var best = Array.from(visible.entries()).sort(function (a, b) { return a[1] - b[1]; })[0];
        setActive(best[0]);
      }, { rootMargin: '-90px 0px -62% 0px', threshold: [0, 1] });

      targets.forEach(function (target) { observer.observe(target); });
    }

    window.addEventListener('scroll', function () {
      var current = targets[0];
      targets.forEach(function (target) {
        if (target.getBoundingClientRect().top <= 120) current = target;
      });
      if (current) setActive(current.id);
    }, { passive: true });
  }

  /* ===== Reading progress ===== */
  function initProgress() {
    var bar = document.querySelector('.read-progress');
    if (!bar) return;
    var update = function () {
      var height = document.documentElement.scrollHeight - window.innerHeight;
      var ratio = height > 0 ? (window.scrollY / height) : 0;
      bar.style.width = Math.min(100, Math.max(0, ratio * 100)) + '%';
    };
    update();
    window.addEventListener('scroll', update, { passive: true });
    window.addEventListener('resize', update);
  }

  /* ===== Back to top ===== */
  function initBackTop() {
    var button = document.querySelector('.back-top');
    if (!button) return;
    var update = function () {
      button.classList.toggle('show', window.scrollY > 560);
    };
    update();
    window.addEventListener('scroll', update, { passive: true });
    button.addEventListener('click', function (event) {
      event.preventDefault();
      window.scrollTo({ top: 0, behavior: 'smooth' });
    });
  }

  /* ===== QA accordion (used by inline onclick) ===== */
  window.toggleQA = function (button) {
    var item = button.closest('.qa-item');
    if (!item) return;
    var open = item.classList.toggle('open');
    button.setAttribute('aria-expanded', open ? 'true' : 'false');
  };
})();
/* SSPARC project page: reveal on scroll, play videos only while visible, live text chips and a lane strip synced to
   the real-robot demo at the top (and, through window.SSPARCTimeline, to the live simulation), the active section in the navigation, and copying the BibTeX. No dependencies. */
(function () {
  "use strict";

  var TRACK_COLOUR = {
    "whole body": "#2f62a8",
    "left arm": "#6b4fae",
    "right arm": "#9a4590",
    "both arms": "#b03f6e"
  };
  var TRACK_ORDER = ["whole body", "left arm", "right arm", "both arms"];
  var reduceMotion = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;

  /* ?static shows every section at once (for screenshots and thumbnails) */
  if (/[?&]static\b/.test(window.location.search)) { document.documentElement.classList.add("static"); }

  function capitalise(s) { return s.charAt(0).toUpperCase() + s.slice(1); }

  /* ---------- reveal on scroll ---------- */
  var reveal = new IntersectionObserver(function (entries) {
    entries.forEach(function (e) {
      if (e.isIntersecting) { e.target.classList.add("in"); reveal.unobserve(e.target); }
    });
  }, { rootMargin: "0px 0px -8% 0px" });
  document.querySelectorAll(".rv").forEach(function (el) { reveal.observe(el); });

  /* ---------- muted loops: load when near, play only while visible ---------- */
  var loops = new IntersectionObserver(function (entries) {
    entries.forEach(function (e) {
      var v = e.target;
      if (e.isIntersecting) {
        if (!v.src && v.dataset.src) { v.src = v.dataset.src; }
        if (!reduceMotion) { var p = v.play(); if (p && p.catch) { p.catch(function () {}); } }
      } else if (!v.paused) {
        v.pause();
      }
    });
  }, { rootMargin: "200px 0px", threshold: 0.15 });
  document.querySelectorAll("video[data-src], .hero-video video").forEach(function (v) { loops.observe(v); });

  /* ---------- navigation: highlight the section in view ---------- */
  var links = {};
  document.querySelectorAll(".nav .links a").forEach(function (a) { links[a.getAttribute("href").slice(1)] = a; });
  var spy = new IntersectionObserver(function (entries) {
    entries.forEach(function (e) {
      var a = links[e.target.id];
      if (!a) { return; }
      if (e.isIntersecting) {
        Object.keys(links).forEach(function (k) { links[k].classList.remove("on"); });
        a.classList.add("on");
      }
    });
  }, { rootMargin: "-45% 0px -50% 0px" });
  Object.keys(links).forEach(function (id) { var s = document.getElementById(id); if (s) { spy.observe(s); } });

  /* ---------- text timelines: live chips and a lane strip synced to a video ---------- */
  function Timeline(video, active, strip) {
    var clip = null, bars = [], playheads = [], shown = "";

    function build() {
      strip.innerHTML = "";
      bars = [];
      playheads = [];
      var wrap = document.createElement("div");
      wrap.className = "playhead-wrap";
      TRACK_ORDER.forEach(function (track) {
        var items = clip.texts.filter(function (t) { return t.track === track; });
        if (!items.length) { return; }
        var name = document.createElement("div");
        name.className = "lane-name";
        name.textContent = track;
        var lane = document.createElement("div");
        lane.className = "lane";
        items.forEach(function (t) {
          var b = document.createElement("i");
          b.style.left = (100 * t.start / clip.duration) + "%";
          b.style.width = (100 * (t.end - t.start) / clip.duration) + "%";
          b.style.background = TRACK_COLOUR[track];
          b.title = capitalise(t.text);
          lane.appendChild(b);
          bars.push({ el: b, t: t });
        });
        /* one playhead per lane, so that it never crosses the lane names */
        var head = document.createElement("span");
        head.className = "playhead";
        lane.appendChild(head);
        playheads.push(head);
        wrap.appendChild(name);
        wrap.appendChild(lane);
      });
      wrap.addEventListener("click", function (ev) {
        var r = wrap.getBoundingClientRect();
        var f = Math.min(1, Math.max(0, (ev.clientX - r.left) / r.width));
        if (video.duration) { video.currentTime = Math.min(f * clip.duration, video.duration - 0.05); }
      });
      wrap.style.cursor = "pointer";
      strip.appendChild(wrap);
    }

    function render() {
      if (!clip) { return; }
      var t = video.currentTime || 0;
      var on = clip.texts.filter(function (x) { return t >= x.start && t < x.end; });
      var key = on.map(function (x) { return x.track + x.text; }).join("|");
      if (key !== shown) {
        shown = key;
        active.innerHTML = "";
        on.sort(function (a, b) { return TRACK_ORDER.indexOf(a.track) - TRACK_ORDER.indexOf(b.track); });
        on.forEach(function (x) {
          var row = document.createElement("div");
          row.className = "chip";
          var trk = document.createElement("span");
          trk.className = "trk";
          trk.textContent = x.track;
          var txt = document.createElement("span");
          txt.className = "txt";
          txt.style.background = TRACK_COLOUR[x.track];
          txt.textContent = capitalise(x.text);
          row.appendChild(trk);
          row.appendChild(txt);
          active.appendChild(row);
        });
        bars.forEach(function (b) { b.el.classList.toggle("on", on.indexOf(b.t) >= 0); });
      }
      var left = (100 * Math.min(t, clip.duration) / clip.duration) + "%";
      playheads.forEach(function (h) { h.style.left = left; });
    }

    return {
      set: function (c) { clip = c; shown = null; build(); render(); },
      render: render
    };
  }

  var timelines = [], looping = false;
  function loop() {
    timelines.forEach(function (tl) { tl.render(); });
    window.requestAnimationFrame(loop);
  }
  function startLoop() { if (!looping) { looping = true; window.requestAnimationFrame(loop); } }
  /* for live_sim.js: a timeline driven by any object with currentTime and duration */
  window.SSPARCTimeline = function (video, active, strip) {
    var tl = Timeline(video, active, strip);
    timelines.push(tl);
    startLoop();
    return tl;
  };

  /* ---------- the real-robot stage demo at the top ---------- */
  var heroVideo = document.getElementById("hero-video");
  if (heroVideo && window.STAGE) {
    var hero = Timeline(heroVideo, document.getElementById("hero-active"), document.getElementById("hero-strip"));
    hero.set(window.STAGE);
    timelines.push(hero);
  }

  /* ---------- the typed-commands recording under it ---------- */
  var typedVideo = document.getElementById("typed-video");
  if (typedVideo && window.TYPED) {
    var typed = Timeline(typedVideo, document.getElementById("typed-active"), document.getElementById("typed-strip"));
    typed.set(window.TYPED);
    timelines.push(typed);
  }

  if (timelines.length) { startLoop(); }

  /* ---------- copy BibTeX ---------- */
  document.querySelectorAll("button.copy").forEach(function (btn) {
    btn.addEventListener("click", function () {
      var text = document.getElementById(btn.dataset.copy).textContent;
      var done = function () { btn.textContent = "Copied"; setTimeout(function () { btn.textContent = "Copy"; }, 1600); };
      if (navigator.clipboard && navigator.clipboard.writeText) {
        navigator.clipboard.writeText(text).then(done, function () {});
      } else {
        var ta = document.createElement("textarea");
        ta.value = text;
        document.body.appendChild(ta);
        ta.select();
        try { document.execCommand("copy"); done(); } catch (err) { /* ignore */ }
        document.body.removeChild(ta);
      }
    });
  });
})();

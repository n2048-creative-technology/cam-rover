// cam-rover dashboard. Plain JS, no build step.
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var canvas = $("video"), ctx = canvas.getContext("2d");
  var ws = null, names = [], bitmap = null, frameMeta = null, depthBitmap = null, view = "camera";
  var perc = null, percAt = 0, tel = null, brain = null;
  var mode = "stop";
  var stick = { steer: 0, throttle: 0, active: false };
  var keys = {};
  var lastSeen = {};

  // ------------------------------------------------------------------ connection
  function connect() {
    var proto = location.protocol === "https:" ? "wss://" : "ws://";
    ws = new WebSocket(proto + location.host + "/ws/ui");
    ws.binaryType = "arraybuffer";
    ws.onopen = function () { badge("b-brain", true); };
    ws.onclose = function () { badge("b-brain", false); badge("b-car", false); setTimeout(connect, 1500); };
    ws.onmessage = function (ev) {
      if (typeof ev.data === "string") onJson(JSON.parse(ev.data)); else onFrame(ev.data);
    };
  }
  function send(obj) { if (ws && ws.readyState === 1) ws.send(JSON.stringify(obj)); }
  function badge(id, on) { var b = $(id); b.classList.toggle("on", on); b.classList.toggle("off", !on); }

  function onJson(m) {
    if (m.t === "hello") { names = m.names || []; }
    else if (m.t === "brain") { brain = m; badge("b-car", m.car); badge("b-det", m.detector); badge("b-depth", m.depth); updateRec(); renderTel(); }
    else if (m.t === "tel") { tel = m; onTelemetry(); }
    else if (m.t === "perc") { perc = m; percAt = performance.now(); logDetections(m); draw(); }
    else if (m.t === "memory") { loadMemory(); }
  }

  function onFrame(buf) {
    var dv = new DataView(buf);
    if (dv.getUint8(0) !== 82) return;
    var kind = dv.getUint8(1);   // "RF" camera frame, "RD" colourised depth
    if (kind === 68) {
      createImageBitmap(new Blob([new Uint8Array(buf, 16)], { type: "image/jpeg" })).then(function (bmp) {
        if (depthBitmap) depthBitmap.close();
        depthBitmap = bmp;
        if (view !== "camera") draw();
      }).catch(function () {});
      return;
    }
    if (kind !== 70) return;
    var meta = { id: dv.getUint32(4, true), ms: dv.getUint32(8, true), w: dv.getUint16(12, true), h: dv.getUint16(14, true) };
    var blob = new Blob([new Uint8Array(buf, 16)], { type: "image/jpeg" });
    createImageBitmap(blob).then(function (bmp) {
      if (bitmap) bitmap.close();
      bitmap = bmp; frameMeta = meta;
      $("novideo").style.display = "none";
      draw();
    }).catch(function () {});
  }

  // ------------------------------------------------------------------ drawing
  var COLORS = ["#ff5c5c", "#58a6ff", "#3fb950", "#d29922", "#bc8cff", "#39c5cf", "#f778ba"];
  function draw() {
    if (!bitmap) return;
    if (canvas.width !== bitmap.width * 2) { canvas.width = bitmap.width * 2; canvas.height = bitmap.height * 2; }
    var W = canvas.width, H = canvas.height;
    if (view === "depth" && depthBitmap) ctx.drawImage(depthBitmap, 0, 0, W, H);
    else ctx.drawImage(bitmap, 0, 0, W, H);
    if (view === "blend" && depthBitmap) { ctx.globalAlpha = 0.5; ctx.drawImage(depthBitmap, 0, 0, W, H); ctx.globalAlpha = 1; }
    // corridor
    ctx.setLineDash([6, 6]); ctx.strokeStyle = "rgba(255,255,255,.25)"; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(W * 0.3, H * 0.45); ctx.lineTo(W * 0.3, H); ctx.moveTo(W * 0.7, H * 0.45); ctx.lineTo(W * 0.7, H); ctx.stroke();
    ctx.setLineDash([]);
    var age = performance.now() - percAt;
    if (perc && age < 1500) {
      ctx.globalAlpha = age > 600 ? 0.4 : 1;
      ctx.font = "bold " + Math.round(H / 26) + "px system-ui";
      perc.d.forEach(function (d) {
        var c = d[0], x1 = d[2] / 1000 * W, y1 = d[3] / 1000 * H, x2 = d[4] / 1000 * W, y2 = d[5] / 1000 * H;
        var col = c === 0 ? COLORS[0] : COLORS[1 + (c % (COLORS.length - 1))];
        ctx.strokeStyle = col; ctx.lineWidth = 3; ctx.strokeRect(x1, y1, x2 - x1, y2 - y1);
        var label = (d[7] ? "★ " : "") + (names[c] || ("#" + c)) + " " + d[1] + "%" + (d[6] ? " · " + (d[6] / 100).toFixed(1) + " m" : "");
        var tw = ctx.measureText(label).width + 8, th = H / 22;
        ctx.fillStyle = col; ctx.fillRect(x1, Math.max(0, y1 - th), tw, th);
        ctx.fillStyle = "#000"; ctx.fillText(label, x1 + 4, Math.max(th, y1) - th * 0.25);
      });
      // obstacle distance per sector (depth): bars rising from the bottom, red < 0.5 m, orange < 1 m
      if (perc.sec) {
        var n = perc.sec.length, sw = W / n;
        ctx.font = "bold " + Math.round(H / 32) + "px system-ui";
        for (var s = 0; s < n; s++) {
          var dm = perc.sec[s] / 100, bh = Math.min(dm / 3, 1) * H * 0.3;
          ctx.fillStyle = dm < 0.5 ? "rgba(248,81,73,.55)" : dm < 1 ? "rgba(210,153,34,.45)" : "rgba(63,185,80,.3)";
          ctx.fillRect(s * sw + 2, H - bh, sw - 4, bh);
          ctx.fillStyle = "#fff";
          ctx.fillText(dm.toFixed(1), s * sw + sw / 2 - H / 40, H - 6);
        }
      }
      // floor-colour free space (fallback, only without depth sectors)
      var f = perc.free;
      for (var i = 0; i < 3 && !perc.sec; i++) {
        var v = f[i] / 1000, h = v * H * 0.55;
        ctx.fillStyle = v < 0.3 ? "rgba(248,81,73,.35)" : "rgba(63,185,80,.25)";
        ctx.fillRect(i * W / 3 + 4, H - h, W / 3 - 8, h);
        if (perc.dist && !perc.sec) {
          var m = perc.dist[i] / 100;
          ctx.fillStyle = m < 0.35 ? "#ff5c5c" : m < 0.8 ? "#d29922" : "#ffffff";
          ctx.font = "bold " + Math.round(H / 18) + "px system-ui";
          ctx.fillText(m.toFixed(2) + " m", i * W / 3 + W / 6 - H / 12, H - 12);
        }
      }
      ctx.globalAlpha = 1;
    }
    // where the explorer is heading
    if (tel && tel.mode === "auto" && tel.tx != null) {
      var tx = tel.tx * W;
      ctx.fillStyle = "#58a6ff";
      ctx.beginPath(); ctx.moveTo(tx, 26); ctx.lineTo(tx - 12, 4); ctx.lineTo(tx + 12, 4); ctx.closePath(); ctx.fill();
    }
    // steering arrow from the decision
    if (tel) {
      var cx = W / 2, cy = H - 10, len = H * 0.25 * (0.3 + tel.throttle), ang = tel.steer * 0.9;
      ctx.strokeStyle = tel.throttle > 0 ? "#3fb950" : "#f85149"; ctx.lineWidth = 5;
      ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx + Math.sin(ang) * len, cy - Math.cos(ang) * len); ctx.stroke();
    }
  }

  // ------------------------------------------------------------------ telemetry
  var spark = {};
  function sparkPush(key, v) {
    var s = spark[key] || (spark[key] = []);
    s.push(v); if (s.length > 120) s.shift();
  }
  function sparkDraw(cv, data) {
    var c = cv.getContext("2d"), w = cv.width = 90, h = cv.height = 18;
    c.clearRect(0, 0, w, h);
    if (data.length < 2) return;
    var mn = Math.min.apply(null, data), mx = Math.max.apply(null, data), rng = mx - mn || 1;
    c.strokeStyle = "#58a6ff"; c.lineWidth = 1; c.beginPath();
    data.forEach(function (v, i) { var x = i / 119 * w, y = h - 1 - (v - mn) / rng * (h - 2); i ? c.lineTo(x, y) : c.moveTo(x, y); });
    c.stroke();
  }
  var ROWS = [
    ["camera → brain fps", function () { return brain && brain.rx_fps; }, "rx_fps"],
    ["detection fps", function () { return brain && brain.infer_fps; }, "infer_fps"],
    ["detection ms", function () { return brain && brain.infer_ms; }, "infer_ms"],
    ["depth fps", function () { return brain && brain.depth ? brain.depth_fps : null; }, "depth_fps"],
    ["depth ms", function () { return brain && brain.depth ? brain.depth_ms : null; }],
    ["nearest ahead m", function () { return perc && perc.dist ? perc.dist[1] / 100 : null; }, "dist_c"],
    ["loop latency ms", function () { return tel && tel.loop_ms; }, "loop_ms"],
    ["perception age ms", function () { return tel && tel.perc_age; }],
    ["WiFi RSSI dBm", function () { return tel && tel.rssi; }, "rssi"],
    ["frame KB", function () { return tel && tel.frame_kb; }],
    ["free heap KB", function () { return tel && tel.heap != null ? Math.round(tel.heap / 1024) : null; }],
    ["free PSRAM KB", function () { return tel && tel.psram != null ? Math.round(tel.psram / 1024) : null; }],
    ["chip °C", function () { return tel && tel.temp; }, "temp"],
    ["uptime", function () { return tel && tel.up != null ? fmtUp(tel.up) : null; }],
    ["UART lines sent", function () { return tel && tel.carout_n; }],
  ];
  function fmtUp(ms) { var s = Math.floor(ms / 1000); return Math.floor(s / 3600) + "h " + Math.floor(s / 60) % 60 + "m " + s % 60 + "s"; }
  function buildTel() {
    var t = $("tel");
    ROWS.forEach(function (r, i) {
      var tr = document.createElement("tr");
      tr.innerHTML = "<td>" + r[0] + "</td><td>" + (r[2] ? '<canvas class="spark" id="sp' + i + '"></canvas>' : "") +
        '</td><td class="v" id="tv' + i + '">–</td>';
      t.appendChild(tr);
    });
  }
  function renderTel() {
    ROWS.forEach(function (r, i) {
      var v = r[1]();
      $("tv" + i).textContent = v == null ? "–" : (typeof v === "number" ? (Math.round(v * 10) / 10) : v);
      if (r[2] && typeof v === "number") { sparkPush(r[2], v); sparkDraw($("sp" + i), spark[r[2]]); }
    });
  }
  function onTelemetry() {
    mode = tel.mode || "stop";
    var ml = $("mode-label"); ml.textContent = mode.toUpperCase(); ml.className = "mode " + mode;
    document.querySelectorAll(".modes button").forEach(function (b) { b.classList.toggle("active", b.dataset.mode === mode); });
    $("d-reason").textContent = tel.reason || "–";
    var st = mode === "auto" && tel.xs ? "explore: " + tel.xs + (tel.tc >= 0 && names[tel.tc] ? " " + names[tel.tc] : "") : "";
    $("d-state").textContent = st; $("d-state").style.display = st ? "" : "none";
    var s = tel.steer || 0, th = tel.throttle || 0;
    var sb = $("d-steer");
    if (s >= 0) { sb.style.left = "50%"; sb.style.width = (s * 50) + "%"; } else { sb.style.left = (50 + s * 50) + "%"; sb.style.width = (-s * 50) + "%"; }
    $("d-thr").style.width = (th * 100) + "%";
    $("d-steer-v").textContent = s.toFixed(2); $("d-thr-v").textContent = th.toFixed(2);
    if (!camFormTouched) syncCamForm();
    $("carout").checked = !!tel.carout;
    renderTel();
  }

  // ------------------------------------------------------------------ detections log
  function logDetections(m) {
    var now = Date.now(), log = $("log");
    m.d.forEach(function (d) {
      var name = names[d[0]] || ("#" + d[0]);
      if (lastSeen[name] && now - lastSeen[name] < 3000) { lastSeen[name] = now; return; }
      lastSeen[name] = now;
      var cx = (d[2] + d[4]) / 2000, where = cx < 0.33 ? "left" : cx > 0.66 ? "right" : "ahead";
      var near = d[6] ? (d[6] / 100).toFixed(1) + " m" : d[5] > 600 ? "near" : d[5] > 420 ? "mid" : "far";
      var li = document.createElement("li");
      li.innerHTML = '<span class="t">' + new Date().toLocaleTimeString() + "</span>" + name + " — " + where + ", " + near + " (" + d[1] + "%)";
      log.insertBefore(li, log.firstChild);
      while (log.children.length > 60) log.removeChild(log.lastChild);
    });
  }

  // ------------------------------------------------------------------ controls
  function setMode(m) { send({ t: "mode", mode: m }); }
  $("estop").onclick = function () { setMode("stop"); };
  document.querySelectorAll(".modes button").forEach(function (b) { b.onclick = function () { setMode(b.dataset.mode); }; });

  var pad = $("pad"), knob = $("knob");
  function padMove(ev) {
    var r = pad.getBoundingClientRect(), R = r.width / 2;
    var x = (ev.clientX - r.left - R) / R, y = (ev.clientY - r.top - R) / R;
    var l = Math.hypot(x, y); if (l > 1) { x /= l; y /= l; }
    stick.steer = x; stick.throttle = Math.max(0, -y); stick.active = true;
    knob.style.left = (R + x * R - 24) + "px"; knob.style.top = (R + y * R - 24) + "px";
  }
  function padEnd() { stick.active = false; stick.steer = stick.throttle = 0; knob.style.left = "66px"; knob.style.top = "66px"; }
  pad.addEventListener("pointerdown", function (e) { pad.setPointerCapture(e.pointerId); padMove(e); });
  pad.addEventListener("pointermove", function (e) { if (stick.active) padMove(e); });
  pad.addEventListener("pointerup", padEnd); pad.addEventListener("pointercancel", padEnd);

  window.addEventListener("keydown", function (e) {
    if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT") return;
    if (e.code === "Space") { e.preventDefault(); setMode("stop"); return; }
    if (e.code === "KeyD" && !e.repeat && !e.ctrlKey && !e.metaKey && !e.altKey) { setView(view === "depth" ? "camera" : "depth"); return; }
    if (e.code.indexOf("Arrow") === 0) e.preventDefault();   // don't scroll the page while driving
    keys[e.code] = true;
  });
  window.addEventListener("keyup", function (e) { keys[e.code] = false; });
  window.addEventListener("blur", function () { keys = {}; padEnd(); });

  $("maxspeed").oninput = function () { $("maxspeed-v").textContent = (+this.value).toFixed(2); };

  function readInput() {
    var steer = 0, thr = 0;
    if (stick.active) { steer = stick.steer; thr = stick.throttle; }
    if (keys.ArrowUp) thr = 1;
    if (keys.ArrowLeft) steer = -1;
    if (keys.ArrowRight) steer = 1;
    var gp = navigator.getGamepads ? navigator.getGamepads()[0] : null;
    if (gp) {
      if (Math.abs(gp.axes[0]) > 0.1) steer = gp.axes[0];
      var rt = gp.buttons[7] ? gp.buttons[7].value : 0;
      if (rt > 0.05) thr = rt;
      if (gp.buttons[1] && gp.buttons[1].pressed) setMode("stop");   // B / circle = stop
    }
    return { steer: steer, throttle: thr * $("maxspeed").value };
  }
  // 10 Hz drive stream while in manual: it doubles as the dead-man signal (the car stops if it ends).
  setInterval(function () {
    if (mode !== "manual") return;
    var i = readInput();
    send({ t: "drive", steer: Math.round(i.steer * 1000) / 1000, throttle: Math.round(i.throttle * 1000) / 1000 });
  }, 100);

  // camera settings
  var camFormTouched = false;
  ["c-size", "c-q", "c-fps", "c-vflip", "c-hmirror"].forEach(function (id) {
    $(id).addEventListener("input", function () { camFormTouched = true; $("c-q-v").textContent = $("c-q").value; $("c-fps-v").textContent = $("c-fps").value; });
  });
  function syncCamForm() {
    if (tel.fsize != null) $("c-size").value = tel.fsize;
    if (tel.quality != null) { $("c-q").value = tel.quality; $("c-q-v").textContent = tel.quality; }
    if (tel.fps != null) { $("c-fps").value = tel.fps; $("c-fps-v").textContent = tel.fps; }
    $("c-vflip").checked = !!tel.vflip; $("c-hmirror").checked = !!tel.hmirror;
  }
  $("c-apply").onclick = function () {
    send({ t: "cam", framesize: +$("c-size").value, quality: +$("c-q").value, fps: +$("c-fps").value,
           vflip: $("c-vflip").checked, hmirror: $("c-hmirror").checked });
    camFormTouched = false;
  };
  $("carout").onchange = function () {
    if (this.checked && !confirm("Send steering decisions to the drive controller over UART?")) { this.checked = false; return; }
    send({ t: "carout", on: this.checked });
  };
  $("record").onchange = function () { send({ t: "record", on: this.checked }); };
  function updateRec() {
    $("record").checked = !!brain.recording;
    $("rec-info").textContent = brain.recording ? "recording: " + brain.rec_frames + " frames" : "";
  }

  function setView(v) {
    view = v;
    document.querySelectorAll(".viewsel button").forEach(function (x) { x.classList.toggle("active", x.dataset.view === v); });
    draw();
  }
  document.querySelectorAll(".viewsel button").forEach(function (b) { b.onclick = function () { setView(b.dataset.view); }; });

  var qv = new URLSearchParams(location.search).get("view");   // ?view=depth | blend
  if (qv === "camera" || qv === "depth" || qv === "blend") setView(qv);

  // room memory
  function loadMemory() {
    fetch("/api/memory").then(function (r) { return r.json(); }).then(function (m) {
      $("room").textContent = m.room;
      var box = $("mem"); box.innerHTML = "";
      (m.items || []).forEach(function (it) {
        var f = document.createElement("figure");
        if (!it.inspected) f.className = "new";
        var ago = Math.round(Date.now() / 1000 - it.last);
        f.innerHTML = '<img loading="lazy" src="/memory/thumbs/' + it.id + '.jpg?v=' + m.version + '" alt="">' +
          "<figcaption><b>" + (it.inspected ? "" : "★ ") + it.name + "</b><br>seen " + it.count + "×" +
          (it.min_dist ? ", ≥ " + it.min_dist.toFixed(1) + " m" : "") + "<br>" + (ago < 60 ? ago + " s ago" : Math.round(ago / 60) + " min ago") +
          "</figcaption>";
        box.appendChild(f);
      });
    }).catch(function () {});
  }
  $("forget").onclick = function () {
    if (confirm("Forget every object the car remembers?")) send({ t: "memory", forget: true });
  };
  setInterval(loadMemory, 10000);   // refresh "seen … ago"
  loadMemory();

  buildTel();
  connect();
})();

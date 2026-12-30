(function () {
  'use strict';

  var DEFAULT_METRICS = {
    straight: {
      label: 'Straight track',
      duration: 10.34,
      position: { noisy: 4.17, filtered: 0.71, unit: 'cm', gain: 82.9 },
      heading: { noisy: 2.19, filtered: 0.42, unit: 'deg', gain: 81.0 },
      speed: { noisy: 0.0495, filtered: 0.0243, unit: 'm/s', gain: 51.0 },
      defaultSignal: 'x',
      image: 'assets/straight-track-overview.png',
      caption: 'Straight-track exported state histories. This is a static source figure, not a live chart.'
    },
    racing: {
      label: 'Racing track',
      duration: 10.64,
      position: { noisy: 4.17, filtered: 0.69, unit: 'cm', gain: 83.5 },
      heading: { noisy: 2.19, filtered: 0.42, unit: 'deg', gain: 80.7 },
      speed: { noisy: 0.0502, filtered: 0.0265, unit: 'm/s', gain: 47.2 },
      defaultSignal: 'y',
      image: 'assets/racing-xy-path.png',
      caption: 'Racing-track exported XY path. This is a static source figure, not a live chart.'
    }
  };

  // Set a path only when the corresponding exporter CSV is archived with the site.
  var DATA_URLS = { straight: null, racing: null, city: null };
  var requestId = 0;

  var state = {
    scenario: 'straight',
    signal: 'x',
    rows: null,
    playing: false,
    index: 0,
    animationFrame: 0,
    metrics: DEFAULT_METRICS
  };

  var root = document.documentElement;
  var qs = function (selector) { return document.querySelector(selector); };
  var qsa = function (selector) { return Array.prototype.slice.call(document.querySelectorAll(selector)); };

  var themeButton = qs('#theme-button');
  var scenarioButtons = qsa('[data-scenario]');
  var signalSelect = qs('#signal-select');
  var timeline = qs('#timeline');
  var playButton = qs('#play-button');
  var timelineOutput = qs('#timeline-output');
  var chart = qs('#trace-chart');
  var plotEmpty = qs('#plot-empty');
  var dataStatus = qs('#data-status');
  var dataProvenance = qs('#data-provenance');
  var staticPlot = qs('#static-plot');
  var staticCaption = qs('#static-caption');

  function isDark() {
    if (root.dataset.theme) return root.dataset.theme === 'dark';
    return window.matchMedia('(prefers-color-scheme: dark)').matches;
  }

  function syncThemeButton() {
    themeButton.setAttribute('aria-pressed', String(isDark()));
  }

  themeButton.addEventListener('click', function () {
    var next = isDark() ? 'light' : 'dark';
    root.dataset.theme = next;
    try { localStorage.setItem('aav-theme', next); } catch (error) {}
    syncThemeButton();
  });
  syncThemeButton();

  function formatNumber(value, digits) {
    return Number(value).toFixed(digits);
  }

  function formatMetric(metric) {
    var digits = metric.unit === 'm/s' ? 4 : 2;
    return formatNumber(metric.noisy, digits) + ' → ' + formatNumber(metric.filtered, digits) + ' ' + metric.unit;
  }

  function updateMetrics() {
    var metric = state.metrics[state.scenario];
    qs('#replay-title').textContent = metric.label;
    qs('#metric-duration').textContent = formatNumber(metric.duration, 2) + ' s';
    qs('#metric-position').textContent = formatMetric(metric.position);
    qs('#metric-position-gain').textContent = formatNumber(metric.position.gain, 1) + '% lower';
    qs('#metric-heading').textContent = formatMetric(metric.heading);
    qs('#metric-heading-gain').textContent = formatNumber(metric.heading.gain, 1) + '% lower';
    qs('#metric-speed').textContent = formatMetric(metric.speed);
    qs('#metric-speed-gain').textContent = formatNumber(metric.speed.gain, 1) + '% lower';
    staticPlot.src = metric.image;
    staticPlot.alt = metric.label + ' localization plot with ideal, noisy and Kalman-filtered signals.';
    staticCaption.textContent = metric.caption;
    signalSelect.value = state.signal;
  }

  function parseCsv(text) {
    var lines = text.trim().split(/\r?\n/).filter(Boolean);
    if (lines.length < 3) throw new Error('Need at least two samples');
    var headers = lines[0].split(',').map(function (header) { return header.trim(); });
    var required = ['time_sec'];
    ['ideal', 'noisy', 'filtered'].forEach(function (series) {
      ['x', 'y', 'theta', 'speed'].forEach(function (signal) {
        required.push(series + '_' + signal);
      });
    });
    if (new Set(headers).size !== headers.length || required.some(key => !headers.includes(key))) {
      throw new Error('Invalid localization columns');
    }
    var previous = -Infinity;
    return lines.slice(1).map(function (line) {
      var values = line.split(',');
      if (values.length !== headers.length) throw new Error('Invalid column count');
      var row = {};
      headers.forEach(function (header, index) {
        if (!values[index].trim() || !Number.isFinite(Number(values[index]))) {
          throw new Error('Invalid sample');
        }
        row[header] = Number(values[index]);
      });
      if (row.time_sec <= previous) throw new Error('Invalid time order');
      previous = row.time_sec;
      return row;
    });
  }

  function readSignal(row, series) {
    var key = series + '_' + state.signal;
    if (state.signal === 'heading') key = series + '_theta';
    var value = row[key];
    return state.signal === 'heading' ? value * (180 / Math.PI) : value;
  }

  function signalLabel() {
    return {
      x: 'x position (m)',
      y: 'y position (m)',
      heading: 'heading (deg)',
      speed: 'speed (m/s)'
    }[state.signal];
  }

  function showEmptyState(message) {
    state.rows = null;
    state.index = 0;
    stopPlayback();
    plotEmpty.hidden = false;
    plotEmpty.querySelector('strong').textContent = message;
    timeline.disabled = true;
    playButton.disabled = true;
    timelineOutput.textContent = 'No trace loaded';
    dataStatus.textContent = 'Trace unavailable';
    dataStatus.classList.add('status-error');
    dataProvenance.textContent = 'Source status: the raw localization CSV export is not present for this scenario. The static exported figure remains as evidence, while the interactive trace stays disabled until the real export is archived.';
    qs('#chart-end-label').textContent = 'trace unavailable';
    ['ideal', 'noisy', 'filtered'].forEach(function (series) {
      qs('#trace-' + series).setAttribute('d', '');
      qs('#point-' + series).style.opacity = '0';
    });
    qs('#chart-cursor').style.opacity = '0';
  }

  function showLoadedState() {
    plotEmpty.hidden = true;
    timeline.disabled = false;
    playButton.disabled = window.matchMedia('(prefers-reduced-motion: reduce)').matches;
    playButton.title = playButton.disabled ? 'Replay disabled when reduced motion is enabled' : '';
    dataStatus.textContent = 'Recorded trace loaded';
    dataStatus.classList.remove('status-error');
    dataProvenance.textContent = 'Source status: loaded from ' + DATA_URLS[state.scenario] + '. This replay reads the recorded exporter output and does not generate substitute points.';
    timeline.max = String(Math.max(state.rows.length - 1, 0));
    timeline.value = '0';
    renderChart();
  }

  function loadData() {
    var id = ++requestId;
    if (!DATA_URLS[state.scenario]) {
      showEmptyState('Recorded trace not found in this checkout.');
      return;
    }
    dataStatus.textContent = 'Checking for recorded trace…';
    dataStatus.classList.remove('status-error');
    fetch(DATA_URLS[state.scenario], { cache: 'no-store' })
      .then(function (response) {
        if (!response.ok) throw new Error('trace not found');
        return response.text();
      })
      .then(function (text) {
        if (id !== requestId) return;
        state.rows = parseCsv(text);
        showLoadedState();
        qs('#replay-card').hidden = false;
      })
      .catch(function () {
        if (id === requestId) showEmptyState('Recorded trace unavailable.');
      });
  }

  function scales(rows) {
    var times = rows.map(function (row) { return row.time_sec; });
    var values = [];
    ['ideal', 'noisy', 'filtered'].forEach(function (series) {
      rows.forEach(function (row) { values.push(readSignal(row, series)); });
    });
    var timeMin = Math.min.apply(null, times);
    var timeMax = Math.max.apply(null, times) || 1;
    var valueMin = Math.min.apply(null, values);
    var valueMax = Math.max.apply(null, values);
    var range = valueMax - valueMin || 1;
    var pad = range * .08;
    valueMin -= pad;
    valueMax += pad;
    return {
      timeMin: timeMin,
      timeMax: timeMax,
      valueMin: valueMin,
      valueMax: valueMax,
      x: function (time) { return 72 + ((time - timeMin) / (timeMax - timeMin || 1)) * 800; },
      y: function (value) { return 340 - ((value - valueMin) / (valueMax - valueMin)) * 300; }
    };
  }

  function pathFor(rows, series, scale) {
    return rows.map(function (row, index) {
      var x = scale.x(row.time_sec).toFixed(2);
      var y = scale.y(readSignal(row, series)).toFixed(2);
      return (index ? 'L' : 'M') + x + ' ' + y;
    }).join(' ');
  }

  function renderChart() {
    if (!state.rows || !state.rows.length) return;
    var scale = scales(state.rows);
    ['ideal', 'noisy', 'filtered'].forEach(function (series) {
      qs('#trace-' + series).setAttribute('d', pathFor(state.rows, series, scale));
    });
    qs('#chart-end-label').textContent = formatNumber(scale.timeMax, 2) + ' s';
    qs('#chart-y-max').textContent = formatNumber(scale.valueMax, state.signal === 'speed' ? 3 : 2);
    qs('#chart-y-mid').textContent = formatNumber((scale.valueMax + scale.valueMin) / 2, state.signal === 'speed' ? 3 : 2);
    qs('#chart-y-min').textContent = formatNumber(scale.valueMin, state.signal === 'speed' ? 3 : 2);
    qs('#plot-unit').textContent = signalLabel();
    qs('#chart-title').textContent = state.metrics[state.scenario].label + ' recorded localization trace';
    qs('#chart-description').textContent = 'Ideal, noisy and Kalman-filtered ' + signalLabel() + ' from the recorded localization export.';
    renderCursor(scale);
  }

  function renderCursor(scale) {
    if (!state.rows || !state.rows.length) return;
    var row = state.rows[state.index] || state.rows[0];
    var x = scale.x(row.time_sec);
    qs('#chart-cursor').setAttribute('x1', x.toFixed(2));
    qs('#chart-cursor').setAttribute('x2', x.toFixed(2));
    qs('#chart-cursor').style.opacity = '1';
    ['ideal', 'noisy', 'filtered'].forEach(function (series) {
      var point = qs('#point-' + series);
      point.setAttribute('cx', x.toFixed(2));
      point.setAttribute('cy', scale.y(readSignal(row, series)).toFixed(2));
      point.style.opacity = '1';
    });
    timelineOutput.textContent = formatNumber(row.time_sec, 2) + ' s';
  }

  function updateCursor() {
    if (!state.rows || !state.rows.length) return;
    state.index = Number(timeline.value);
    renderCursor(scales(state.rows));
  }

  function stopPlayback() {
    if (state.animationFrame) window.cancelAnimationFrame(state.animationFrame);
    state.animationFrame = 0;
    state.playing = false;
    playButton.textContent = 'Play replay';
    playButton.setAttribute('aria-pressed', 'false');
  }

  function playFrame(timestamp) {
    if (!state.playing) return;
    if (!playFrame.last) playFrame.last = timestamp;
    if (timestamp - playFrame.last > 70) {
      state.index += 1;
      playFrame.last = timestamp;
      timeline.value = String(state.index);
      updateCursor();
    }
    if (state.index >= state.rows.length - 1) {
      stopPlayback();
      playFrame.last = 0;
      return;
    }
    state.animationFrame = window.requestAnimationFrame(playFrame);
  }

  function togglePlayback() {
    if (!state.rows || !state.rows.length) return;
    if (state.playing) {
      stopPlayback();
      return;
    }
    if (state.index >= state.rows.length - 1) {
      state.index = 0;
      timeline.value = '0';
      updateCursor();
    }
    state.playing = true;
    playButton.textContent = 'Pause replay';
    playButton.setAttribute('aria-pressed', 'true');
    playFrame.last = 0;
    state.animationFrame = window.requestAnimationFrame(playFrame);
  }

  function setScenario(scenario) {
    if (!DEFAULT_METRICS[scenario]) return;
    stopPlayback();
    state.scenario = scenario;
    state.signal = DEFAULT_METRICS[scenario].defaultSignal;
    state.rows = null;
    state.index = 0;
    scenarioButtons.forEach(function (button) {
      var active = button.dataset.scenario === scenario;
      button.classList.toggle('is-active', active);
      button.setAttribute('aria-pressed', String(active));
    });
    updateMetrics();
    showEmptyState('Checking for recorded trace…');
    loadData();
  }

  scenarioButtons.forEach(function (button) {
    button.addEventListener('click', function () { setScenario(button.dataset.scenario); });
  });
  signalSelect.addEventListener('change', function () {
    state.signal = signalSelect.value;
    if (state.rows) renderChart();
    qs('#plot-unit').textContent = signalLabel();
  });
  timeline.addEventListener('input', updateCursor);
  playButton.addEventListener('click', togglePlayback);
  document.addEventListener('visibilitychange', function () {
    if (document.hidden) stopPlayback();
  });
  window.addEventListener('beforeunload', stopPlayback);

  updateMetrics();
  setScenario('straight');
}());

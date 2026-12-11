/* Strict ES5 MSFS 2024 EFB client talking to the local MeridianATC engine. */
(function () {
    'use strict';

    var PORT = 8787;
    var BASE = 'http://127.0.0.1:' + PORT;
    var LINES = 40;

    var PHRASES = {
        preflight: ['request clearance', 'request pushback', 'radio check'],
        cleared: ['ready to taxi', 'request pushback'],
        pushback: ['ready to taxi'],
        taxi_out: ['holding short, ready for departure', 'say again'],
        holding_short: ['holding short, ready for departure'],
        lined_up: ['ready for departure'],
        takeoff: ['with you, climbing', 'request climb'],
        departure: ['with you, climbing', 'request climb', 'request direct'],
        enroute: ['request climb', 'request descent', 'request direct'],
        descent: ['request descent', 'request approach', 'field in sight'],
        approach: ['request approach', 'field in sight', 'going around'],
        landing: ['going around', 'request taxi to parking'],
        landed: ['request taxi to parking'],
        taxi_in: ['request taxi to parking']
    };

    var phrasesLoaded = false;
    var lastFeedKey = '';
    var lastPhase = null;
    var stationsAt = 0;

    function $(id) { return document.getElementById(id); }

    function request(method, path, body, onOk, onFail) {
        var xhr = new XMLHttpRequest();
        try {
            xhr.open(method, BASE + path + (method === 'GET' ? (path.indexOf('?') < 0 ? '?' : '&') + 't=' + Date.now() : ''), true);
            xhr.timeout = 3000;
            xhr.setRequestHeader('Content-Type', 'application/json');
            xhr.onreadystatechange = function () {
                if (xhr.readyState !== 4) return;
                if (xhr.status >= 200 && xhr.status < 300) {
                    var parsed = null;
                    try { parsed = JSON.parse(xhr.responseText); } catch (e) { }
                    if (onOk) onOk(parsed);
                } else if (onFail) {
                    onFail(xhr.status);
                }
            };
            xhr.onerror = function () { if (onFail) onFail(0); };
            xhr.send(method === 'POST' ? JSON.stringify(body || {}) : null);
        } catch (e) {
            if (onFail) onFail(-1);
        }
    }

    function mhz(v) { return v ? Number(v).toFixed(3) : '---.---'; }

    function loadPhrases() {
        request('GET', '/api/phrases', null, function (data) {
            if (!data || !data.phrases) return;
            for (var k in data.phrases) {
                if (data.phrases.hasOwnProperty(k)) PHRASES[k] = data.phrases[k];
            }
            phrasesLoaded = true;
            lastPhase = null;
        });
    }

    function paintReplies(phase) {
        if (phase === lastPhase) return;
        lastPhase = phase;
        var box = $('efb-replies');
        if (!box) return;
        box.innerHTML = '';
        var list = PHRASES[phase] || ['say again', 'radio check'];
        for (var i = 0; i < list.length; i++) {
            (function (phrase) {
                var btn = document.createElement('span');
                btn.className = 'efb-reply';
                btn.textContent = phrase.charAt(0).toUpperCase() + phrase.slice(1);
                btn.addEventListener('click', function () {
                    request('POST', '/api/say', { text: phrase }, tick);
                });
                box.appendChild(btn);
            })(list[i]);
        }
    }

    function paintFeed(rows) {
        var feed = $('efb-feed');
        if (!feed) return;
        var list = (rows || []).slice(-LINES);
        var key = '';
        for (var i = 0; i < list.length; i++) key += (list[i].at || i) + ':' + (list[i].text || '') + '|';
        if (key === lastFeedKey) return;
        lastFeedKey = key;
        feed.innerHTML = '';
        for (i = 0; i < list.length; i++) {
            var item = list[i];
            var div = document.createElement('div');
            var cls = item.kind === 'pilot' ? 'efb-msg efb-msg-pilot' : 'efb-msg efb-msg-atc';
            div.className = cls;
            var who = document.createElement('div');
            who.className = 'efb-msg-who';
            who.textContent = item.speaker || (item.kind === 'pilot' ? 'YOU' : 'ATC');
            var body = document.createElement('div');
            body.textContent = item.text || '';
            div.appendChild(who);
            div.appendChild(body);
            feed.appendChild(div);
        }
        feed.scrollTop = feed.scrollHeight;
    }

    function refreshStations(icao, activeFreq) {
        var now = Date.now();
        if (!icao || now - stationsAt < 10000) return;
        stationsAt = now;
        request('GET', '/api/frequencies?icao=' + encodeURIComponent(icao), null, function (data) {
            var box = $('efb-stations');
            if (!box || !data || !data.frequencies) return;
            box.innerHTML = '';
            var items = data.frequencies;
            for (var i = 0; i < items.length; i++) {
                (function (st) {
                    var row = document.createElement('div');
                    var on = activeFreq && Math.abs(Number(activeFreq) - Number(st.frequency_mhz)) < 0.004;
                    row.className = 'efb-station-row' + (on ? ' is-on' : '');
                    var left = document.createElement('span');
                    left.textContent = (st.callsign || st.type || 'ATC');
                    var right = document.createElement('span');
                    right.textContent = mhz(st.frequency_mhz);
                    row.appendChild(left);
                    row.appendChild(right);
                    row.addEventListener('click', function () {
                        request('POST', '/api/tune', { frequency_mhz: st.frequency_mhz, radio: 1 }, tick);
                    });
                    box.appendChild(row);
                })(items[i]);
            }
        });
    }

    function paintState(state) {
        var link = $('efb-link');
        link.textContent = state.connected ? 'LINKED' : 'NO SIM';
        link.className = 'efb-pill' + (state.connected ? ' is-on' : '');
        var fl = state.flight || {};
        var phase = fl.phase || 'preflight';
        $('efb-phase').textContent = String(phase).toUpperCase().replace(/_/g, ' ');
        var fo = state.autonomous || {};
        $('efb-fo').textContent = fo.enabled ? 'FO FLYING' : 'FO OFF';
        var radio = state.radio || {};
        $('efb-com1').textContent = mhz(radio.com1);
        $('efb-com1-name').textContent = radio.station || 'No station';
        $('efb-stby').textContent = mhz(radio.com1_standby);
        $('efb-com2').textContent = mhz(radio.com2);
        var pos = state.position || {};
        $('efb-sqk').textContent = fl.squawk || pos.squawk || '----';
        $('efb-atis').textContent = state.atis_letter || '–';
        var wx = state.weather;
        if (wx) {
            $('efb-wx').textContent = 'QNH ' + wx.qnh_hpa + ' · Wind ' + Math.round(wx.wind_dir || 0) + '/' + Math.round(wx.wind_kt || 0);
        }
        var cpd = (state.cpdlc || {}).pending || null;
        var cpdBox = $('efb-cpdlc');
        if (cpdBox) {
            cpdBox.style.display = cpd ? 'block' : 'none';
            if (cpd) $('efb-cpdlc-text').textContent = typeof cpd === 'string' ? cpd : (cpd.text || '');
        }
        paintReplies(phase);
        refreshStations(fl.departure || fl.destination || '', radio.com1 || 0);
    }

    function tick() {
        if (!phrasesLoaded) loadPhrases();
        request('GET', '/api/state', null, function (st) {
            if (st) paintState(st);
        }, function () {
            $('efb-link').textContent = 'OFFLINE';
            $('efb-link').className = 'efb-pill';
        });
        request('GET', '/api/transcript?limit=' + LINES, null, function (d) {
            if (d) paintFeed(d.transmissions);
        });
    }

    function wire() {
        $('efb-swap').addEventListener('click', function () { request('POST', '/api/swap', { radio: 1 }, tick); });
        $('efb-atis-btn').addEventListener('click', function () { request('POST', '/api/atis', {}, tick); });
        $('efb-send').addEventListener('click', function () {
            var input = $('efb-input');
            var txt = (input.value || '').replace(/^\s+|\s+$/g, '');
            if (!txt) return;
            input.value = '';
            request('POST', '/api/say', { text: txt }, tick);
        });
        $('efb-input').addEventListener('keydown', function (ev) {
            if ((ev.key || ev.keyCode) === 'Enter' || ev.keyCode === 13) {
                ev.preventDefault();
                $('efb-send').click();
            }
        });
        var ptt = $('efb-ptt');
        ptt.addEventListener('mousedown', function () { request('POST', '/api/ptt/start', {}); });
        ptt.addEventListener('mouseup', function () { request('POST', '/api/ptt/stop', {}); });
        ptt.addEventListener('mouseleave', function () { request('POST', '/api/ptt/stop', {}); });
        var cpdBtns = document.querySelectorAll('#efb-cpdlc [data-cpdlc]');
        for (var i = 0; i < cpdBtns.length; i++) {
            (function (btn) {
                btn.addEventListener('click', function () {
                    request('POST', '/api/cpdlc', { response: btn.getAttribute('data-cpdlc') }, tick);
                });
            })(cpdBtns[i]);
        }
        loadPhrases();
        tick();
        setInterval(tick, 600);
    }

    if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', wire);
    else wire();
})();

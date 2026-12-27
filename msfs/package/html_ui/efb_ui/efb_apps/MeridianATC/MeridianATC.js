/* Strict ES5 MSFS 2024 EFB app (html_ui/efb_ui/efb_apps/MeridianATC/MeridianATC.js). */
(function () {
    'use strict';

    var PORT = 8787;
    var BASE = 'http://127.0.0.1:' + PORT;
    var LINES = 40;
    var APP_ID = 'MeridianATC';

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
    var ARRIVING = { descent: 1, approach: 1, landing: 1, landed: 1, taxi_in: 1, parked: 1 };
    var AIRBORNE = { takeoff: 1, departure: 1, enroute: 1, descent: 1, approach: 1, landing: 1 };

    var phrasesLoaded = false;
    var phrasesAt = 0;
    var vfrPhrases = {};
    var vfrCircuit = [];
    var lastFeedKey = '';
    var lastPhaseKey = null;
    var stationsFor = '';
    var stationsFreq = '';
    var stationsAt = 0;
    var lastState = {};
    var holding = false;
    var focused = false;
    var stateInFlight = false;
    var feedInFlight = false;
    var stateSeq = 0;
    var feedSeq = 0;
    var timer = null;
    var releaseFocus = function () { };
    var releasePtt = function () { };

    function $(id) { return document.getElementById(id); }

    function request(method, path, body, onOk, onFail) {
        var xhr = new XMLHttpRequest();
        var settled = false;
        function finishOk(parsed) {
            if (settled) return;
            settled = true;
            if (onOk) onOk(parsed);
        }
        function finishFail(status) {
            if (settled) return;
            settled = true;
            if (onFail) onFail(status);
        }
        try {
            xhr.open(method, BASE + path + (method === 'GET' ? (path.indexOf('?') < 0 ? '?' : '&') + 't=' + Date.now() : ''), true);
            xhr.timeout = 3000;
            if (method === 'POST') {
                xhr.setRequestHeader('Content-Type', 'application/json');
            }
            xhr.onreadystatechange = function () {
                if (xhr.readyState !== 4) return;
                if (xhr.status >= 200 && xhr.status < 300) {
                    var parsed = null;
                    try { parsed = JSON.parse(xhr.responseText); } catch (e) { }
                    finishOk(parsed);
                } else {
                    finishFail(xhr.status);
                }
            };
            xhr.ontimeout = function () { finishFail(0); };
            xhr.onerror = function () { finishFail(0); };
            xhr.send(method === 'POST' ? JSON.stringify(body || {}) : null);
        } catch (e) {
            finishFail(-1);
        }
    }

    function mhz(v) { return v ? Number(v).toFixed(3) : '---.---'; }

    function buildMarkup(root) {
        if ($('efb-link')) return;
        root.innerHTML =
            '<div class="efb-shell">' +
            '  <div class="efb-header">' +
            '    <div class="efb-title">MeridianATC</div>' +
            '    <div class="efb-badges">' +
            '      <span class="efb-pill" id="efb-link">OFFLINE</span>' +
            '      <span class="efb-pill" id="efb-phase">PREFLIGHT</span>' +
            '      <span class="efb-pill efb-fo-btn" id="efb-fo">FO OFF</span>' +
            '    </div>' +
            '  </div>' +
            '  <div class="efb-columns">' +
            '    <div class="efb-col efb-col-left">' +
            '      <div class="efb-card">' +
            '        <div class="efb-label">COM 1</div>' +
            '        <div class="efb-radio-row">' +
            '          <span class="efb-freq" id="efb-com1">---.---</span>' +
            '          <span class="efb-station" id="efb-com1-name">No station</span>' +
            '        </div>' +
            '        <div class="efb-radio-sub">' +
            '          <span>STBY <strong id="efb-stby">---.---</strong></span>' +
            '          <span class="efb-btn" id="efb-swap">SWAP</span>' +
            '        </div>' +
            '        <div class="efb-radio-sub">' +
            '          <span>COM2 <strong id="efb-com2">---.---</strong></span>' +
            '          <span>SQK <strong id="efb-sqk">----</strong></span>' +
            '          <span>ATIS <strong id="efb-atis">\u2013</strong></span>' +
            '        </div>' +
            '      </div>' +
            '      <div class="efb-card" id="efb-cpdlc" style="display:none">' +
            '        <div class="efb-label">CPDLC UPLINK</div>' +
            '        <div class="efb-cpdlc-text" id="efb-cpdlc-text"></div>' +
            '        <div class="efb-cpdlc-row">' +
            '          <span class="efb-btn" data-cpdlc="WILCO">WILCO</span>' +
            '          <span class="efb-btn" data-cpdlc="ROGER">ROGER</span>' +
            '          <span class="efb-btn" data-cpdlc="STANDBY">STANDBY</span>' +
            '          <span class="efb-btn efb-btn-warn" data-cpdlc="UNABLE">UNABLE</span>' +
            '        </div>' +
            '      </div>' +
            '      <div class="efb-card">' +
            '        <div class="efb-label">WEATHER / ATIS</div>' +
            '        <div class="efb-wx" id="efb-wx">\u2013</div>' +
            '        <span class="efb-btn" id="efb-atis-btn">Play ATIS</span>' +
            '      </div>' +
            '      <div class="efb-card efb-grow">' +
            '        <div class="efb-label">FREQUENCIES</div>' +
            '        <div id="efb-stations"></div>' +
            '      </div>' +
            '    </div>' +
            '    <div class="efb-col efb-col-right">' +
            '      <div class="efb-feed" id="efb-feed"></div>' +
            '      <div class="efb-replies" id="efb-replies"></div>' +
            '      <div class="efb-compose">' +
            '        <input class="efb-input" id="efb-input" type="text" placeholder="Type ATC message..." maxlength="200" />' +
            '        <span class="efb-btn efb-btn-primary" id="efb-send">Send</span>' +
            '        <span class="efb-btn" id="efb-ptt">PTT</span>' +
            '      </div>' +
            '    </div>' +
            '  </div>' +
            '</div>';
    }

    function loadPhrases() {
        var now = Date.now();
        if (!phrasesLoaded && now - phrasesAt < 5000) return;
        phrasesAt = now;
        request('GET', '/api/phrases', null, function (data) {
            if (!data || !data.phrases) return;
            for (var k in data.phrases) {
                if (data.phrases.hasOwnProperty(k)) PHRASES[k] = data.phrases[k];
            }
            if (data.vfr_phrases) vfrPhrases = data.vfr_phrases;
            if (data.vfr_circuit && data.vfr_circuit.length) vfrCircuit = data.vfr_circuit;
            phrasesLoaded = true;
            lastPhaseKey = null;
        });
    }

    function paintReplies(phase, flight) {
        var rules = String((flight && flight.rules) || 'IFR').toUpperCase();
        var pattern = !!(flight && flight.pattern_work);
        var key = phase + ':' + rules + ':' + (pattern ? '1' : '0');
        if (key === lastPhaseKey) return;
        lastPhaseKey = key;
        var box = $('efb-replies');
        if (!box) return;
        box.innerHTML = '';
        var list = PHRASES[phase] || ['say again', 'radio check'];
        if (rules === 'VFR') {
            if (pattern && AIRBORNE[phase] && vfrCircuit.length) {
                list = vfrCircuit;
            } else if (vfrPhrases[phase] && vfrPhrases[phase].length) {
                list = vfrPhrases[phase];
            }
        }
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

    function kindOf(kind) {
        if (kind === 'atc' || kind === 'atis') return 'atc';
        if (kind === 'pilot') return 'pilot';
        if (kind === 'crew') return 'crew';
        return 'traffic';
    }

    function paintFeed(rows) {
        var feed = $('efb-feed');
        if (!feed) return;
        var list = (rows || []).slice(-LINES);
        var key = '';
        for (var i = 0; i < list.length; i++) {
            key += (list[i].at || i) + ':' + (list[i].text || '') + '|';
        }
        if (key === lastFeedKey) return;
        lastFeedKey = key;
        feed.innerHTML = '';
        for (i = 0; i < list.length; i++) {
            var item = list[i];
            var k = kindOf(item.kind);
            var div = document.createElement('div');
            div.className = 'efb-msg efb-msg-' + k;
            if (k !== 'traffic') {
                var who = document.createElement('div');
                who.className = 'efb-msg-who';
                who.textContent = item.kind === 'atis' ? 'ATIS'
                    : (item.speaker || (k === 'pilot' ? 'YOU' : k === 'crew' ? 'CREW' : 'ATC'));
                div.appendChild(who);
            }
            var body = document.createElement('div');
            body.textContent = k === 'traffic' && item.speaker
                ? item.speaker + ': ' + (item.text || '') : (item.text || '');
            div.appendChild(body);
            feed.appendChild(div);
        }
        feed.scrollTop = feed.scrollHeight;
    }

    function refreshStations(ident, activeFreq) {
        var now = Date.now();
        var freqKey = activeFreq ? String(activeFreq) : '';
        if (!ident || (ident === stationsFor && freqKey === stationsFreq
                && now - stationsAt < 10000)) return;
        stationsAt = now;
        stationsFor = ident;
        stationsFreq = freqKey;
        request('GET', '/api/frequencies?ident=' + encodeURIComponent(ident), null, function (data) {
            var box = $('efb-stations');
            if (!box || !data || !data.stations) return;
            box.innerHTML = '';
            var items = data.stations;
            for (var i = 0; i < items.length; i++) {
                (function (st) {
                    var carrier = Number(st.carrier || st.mhz || 0);
                    var label = st.callsign || st.position || 'ATC';
                    var row = document.createElement('div');
                    var on = activeFreq && carrier && Math.abs(Number(activeFreq) - carrier) < 0.004;
                    row.className = 'efb-station-row' + (on ? ' is-on' : '');
                    var left = document.createElement('span');
                    left.textContent = st.position ? (st.position + ' \u00b7 ' + label) : label;
                    var right = document.createElement('span');
                    right.textContent = st.mhz ? String(st.mhz) : mhz(carrier);
                    row.appendChild(left);
                    row.appendChild(right);
                    if (carrier) {
                        row.addEventListener('click', function () {
                            request('POST', '/api/tune', { mhz: carrier, standby: true, radio: 1 }, tick);
                        });
                    }
                    box.appendChild(row);
                })(items[i]);
            }
        });
    }

    function paintState(state) {
        lastState = state;
        var link = $('efb-link');
        if (link) {
            link.textContent = state.connected ? 'LINKED' : 'NO SIM';
            link.className = 'efb-pill' + (state.connected ? ' is-on' : '');
        }
        var fl = state.flight || {};
        var phase = fl.phase || 'preflight';
        if ($('efb-phase')) $('efb-phase').textContent = String(phase).toUpperCase().replace(/_/g, ' ');
        var fo = state.autonomous || {};
        var foBtn = $('efb-fo');
        if (foBtn) {
            foBtn.textContent = fo.error ? 'FO FAILED' : fo.enabled ? 'FO FLYING' : 'FO OFF';
            foBtn.className = 'efb-pill efb-fo-btn' + (fo.error ? ' is-err' : fo.enabled ? ' is-on' : '');
        }
        var radio = state.radio || {};
        var dead = radio.powered === false;
        if ($('efb-com1')) $('efb-com1').textContent = mhz(radio.com1);
        if ($('efb-com1-name')) $('efb-com1-name').textContent = dead ? 'No power' : (radio.station || 'No station');
        if ($('efb-stby')) $('efb-stby').textContent = mhz(radio.com1_standby);
        if ($('efb-com2')) $('efb-com2').textContent = mhz(radio.com2);
        var pos = state.position || {};
        if ($('efb-sqk')) $('efb-sqk').textContent = fl.squawk || pos.squawk || '----';
        if ($('efb-atis')) $('efb-atis').textContent = state.atis_letter || '\u2013';
        var wx = state.weather;
        if ($('efb-wx')) {
            if (wx) {
                $('efb-wx').textContent = 'QNH ' + wx.qnh_hpa + ' \u00b7 Wind ' + Math.round(wx.wind_dir || 0) + '/' + Math.round(wx.wind_kt || 0);
            } else {
                $('efb-wx').textContent = '\u2013';
            }
        }
        var cpd = (state.cpdlc || {}).pending || null;
        var cpdBox = $('efb-cpdlc');
        if (cpdBox) {
            cpdBox.style.display = cpd ? 'block' : 'none';
            if (cpd && $('efb-cpdlc-text')) {
                $('efb-cpdlc-text').textContent = typeof cpd === 'string' ? cpd : (cpd.text || '');
            }
        }
        paintReplies(phase, fl);
        var field = ARRIVING[phase] ? fl.destination : fl.departure;
        refreshStations(field || radio.here || '', dead ? 0 : (radio.com1 || 0));
    }

    function tick() {
        if (!phrasesLoaded) loadPhrases();
        if (!stateInFlight) {
            stateInFlight = true;
            var myStateSeq = ++stateSeq;
            request('GET', '/api/state', null, function (st) {
                stateInFlight = false;
                if (myStateSeq === stateSeq && st) paintState(st);
            }, function () {
                stateInFlight = false;
                if (myStateSeq !== stateSeq) return;
                if ($('efb-link')) {
                    $('efb-link').textContent = 'OFFLINE';
                    $('efb-link').className = 'efb-pill';
                }
            });
        }
        if (!feedInFlight) {
            feedInFlight = true;
            var myFeedSeq = ++feedSeq;
            request('GET', '/api/transcript?limit=' + LINES, null, function (d) {
                feedInFlight = false;
                if (myFeedSeq === feedSeq && d) paintFeed(d.transmissions);
            }, function () {
                feedInFlight = false;
            });
        }
    }

    function wire(root) {
        buildMarkup(root);
        var guid = 'meridianatc-efb-' + Date.now();
        function coherent(name) {
            try {
                if (typeof Coherent === 'undefined' || !Coherent.trigger) return;
                if (name === 'FOCUS_INPUT_FIELD') {
                    Coherent.trigger(name, guid, '', '', '', false);
                } else {
                    Coherent.trigger(name, guid);
                }
            } catch (e) { }
        }
        releaseFocus = function () {
            if (!focused) return;
            focused = false;
            coherent('UNFOCUS_INPUT_FIELD');
        };
        releasePtt = function () {
            if (!holding) return;
            holding = false;
            var pttEl = $('efb-ptt');
            if (pttEl) pttEl.className = 'efb-btn';
            request('POST', '/api/ptt/stop', {});
        };

        var swap = $('efb-swap');
        if (swap) swap.addEventListener('click', function () { request('POST', '/api/swap', { radio: 1 }, tick); });
        var foBtn = $('efb-fo');
        if (foBtn) foBtn.addEventListener('click', function () {
            var cur = (lastState && lastState.autonomous) || {};
            request('POST', '/api/autonomous', { enabled: !cur.enabled }, tick);
        });
        var atisBtn = $('efb-atis-btn');
        if (atisBtn) atisBtn.addEventListener('click', function () { request('POST', '/api/atis', {}, tick); });

        var input = $('efb-input');
        var send = $('efb-send');
        if (send && input) {
            function sendTyped() {
                var txt = (input.value || '').replace(/^\s+|\s+$/g, '');
                if (!txt) return;
                input.value = '';
                request('POST', '/api/say', { text: txt }, tick, function () {
                    if (!input.value) input.value = txt;
                });
            }
            send.addEventListener('mousedown', function (ev) {
                ev.preventDefault();
                sendTyped();
            });
            input.addEventListener('focus', function () {
                focused = true;
                coherent('FOCUS_INPUT_FIELD');
            });
            input.addEventListener('blur', releaseFocus);
            input.addEventListener('keydown', function (ev) {
                var key = ev.key || ev.keyCode;
                if (key === 'Enter' || key === 13) {
                    ev.preventDefault();
                    sendTyped();
                } else if (key === 'Escape' || key === 27) {
                    input.blur();
                }
            });
        }
        var ptt = $('efb-ptt');
        if (ptt) {
            ptt.addEventListener('mousedown', function (ev) {
                if (ev) ev.preventDefault();
                holding = true;
                ptt.className = 'efb-btn efb-btn-primary';
                request('POST', '/api/ptt/start', {});
            });
            ptt.addEventListener('mouseup', releasePtt);
            ptt.addEventListener('mouseleave', releasePtt);
        }
        function onWindowRelease() {
            releasePtt();
            releaseFocus();
        }
        window.removeEventListener('mouseup', releasePtt);
        window.addEventListener('mouseup', releasePtt);
        window.addEventListener('blur', onWindowRelease);
        window.addEventListener('pagehide', onWindowRelease);
        window.addEventListener('beforeunload', onWindowRelease);
        destroy._onWindowRelease = onWindowRelease;
        var cpdBtns = document.querySelectorAll('#efb-cpdlc [data-cpdlc]');
        for (var i = 0; i < cpdBtns.length; i++) {
            (function (btn) {
                btn.addEventListener('click', function () {
                    request('POST', '/api/cpdlc', { answer: btn.getAttribute('data-cpdlc') }, tick);
                });
            })(cpdBtns[i]);
        }
        loadPhrases();
        tick();
        if (timer) clearInterval(timer);
        timer = setInterval(tick, 600);
    }

    function destroy() {
        window.removeEventListener('mouseup', releasePtt);
        if (destroy._onWindowRelease) {
            window.removeEventListener('blur', destroy._onWindowRelease);
            window.removeEventListener('pagehide', destroy._onWindowRelease);
            window.removeEventListener('beforeunload', destroy._onWindowRelease);
            destroy._onWindowRelease = null;
        }
        releasePtt();
        releaseFocus();
        stateInFlight = false;
        feedInFlight = false;
        if (timer) {
            clearInterval(timer);
            timer = null;
        }
    }

    // Native MSFS 2024 EFB host registration (html_ui/efb_ui/efb_apps/MeridianATC/).
    // The EFB container exposes window.EFB_API.use(AppClass) and window.msfssdk;
    // use() throws until the container bus is ready, so retry with a bound.
    var STYLE_ID = 'meridianatc-efb-css';
    var APP_ICON = 'coui://html_ui/icons/toolbar/ICON_TOOLBAR_MERIDIANATC.svg';

    function getSdk() {
        if (typeof window === 'undefined') return null;
        return window.msfssdk || (typeof msfssdk !== 'undefined' ? msfssdk : null);
    }

    function injectStyle() {
        if ($(STYLE_ID)) return;
        var head = document.head || document.getElementsByTagName('head')[0];
        if (!head) return;
        var link = document.createElement('link');
        link.id = STYLE_ID;
        link.rel = 'stylesheet';
        link.type = 'text/css';
        link.href = 'coui://html_ui/efb_ui/efb_apps/MeridianATC/MeridianATC.css';
        head.appendChild(link);
    }

    function createView(sdk) {
        function View(props) {
            var self = this;
            if (typeof Reflect !== 'undefined' && Reflect.construct) {
                try {
                    self = Reflect.construct(sdk.DisplayComponent, [props || {}], View);
                } catch (e) { }
            }
            if (!(self instanceof View)) self = this;
            self.props = props || {};
            self._rootRef = sdk.FSComponent.createRef();
            return self;
        }
        View.prototype = Object.create(sdk.DisplayComponent.prototype);
        View.prototype.constructor = View;
        View.prototype.render = function () {
            var h = sdk.FSComponent.buildComponent;
            return h('div', { class: 'efb-root', ref: this._rootRef });
        };
        View.prototype.onAfterRender = function () {
            var root = this._rootRef.instance;
            if (root) wire(root);
        };
        View.prototype.destroy = function () {
            destroy();
            if (sdk.DisplayComponent.prototype.destroy) {
                sdk.DisplayComponent.prototype.destroy.call(this);
            }
        };
        return View;
    }

    function registerNative() {
        var sdk = getSdk();
        if (!sdk || !sdk.Subject || !sdk.FSComponent || !sdk.DisplayComponent) return false;
        if (typeof window === 'undefined' || !window.EFB_API
                || typeof window.EFB_API.use !== 'function') return false;
        var View = createView(sdk);
        function MeridianEfbApp() {
            this.available = sdk.Subject.create(true);
            this.BootMode = 0;
            this.SuspendMode = 0;
            this._isReady = false;
            this._favoriteIndex = -1;
            this._unitsSettingsManager = undefined;
            this.bus = null;
        }
        MeridianEfbApp.prototype = {
            constructor: MeridianEfbApp,
            get name() { return 'MeridianATC'; },
            get internalName() { return APP_ID; },
            get icon() { return APP_ICON; },
            get isReady() { return this._isReady; },
            get favoriteIndex() { return this._favoriteIndex; },
            set favoriteIndex(value) { this._favoriteIndex = value; },
            get compatibleAircraftModels() { return undefined; },
            get unitsSettingsManager() { return this._unitsSettingsManager; },
            getIsSearchable: function () { return true; },
            getIsFavoritable: function () { return true; },
            getVersion: function () { return '2.1.1'; },
            install: function () { return Promise.resolve(); },
            _install: function (props) {
                this.bus = props && props.bus;
                this._unitsSettingsManager = props
                    && (props.unitsSettingManager || props.unitsSettingsManager);
                this.notificationManager = props && props.notificationManager;
                this.efbSettingsManager = props && props.efbSettingsManager;
                this.options = props && props.options;
                this._isReady = true;
                try {
                    if (window.Coherent && typeof window.Coherent.trigger === 'function') {
                        window.Coherent.trigger('EFB_APP_INSTALLED', 'MeridianATC',
                            APP_ID, '1.0.3', '2.1.1');
                    }
                } catch (e) { }
                return this.install(props);
            },
            render: function () {
                return sdk.FSComponent.buildComponent(View, { bus: this.bus });
            },
            onOpen: function () { },
            onResume: function () { },
            onPause: function () { },
            onClose: function () { },
            onUpdate: function () { },
            routeGamepadInteractionEvent: function () { },
            handlePageKeyAction: function () { },
            destroy: function () { }
        };
        try {
            injectStyle();
            window.EFB_API.use(MeridianEfbApp);
            return true;
        } catch (e) {
            return false;
        }
    }

    function registerWhenReady(attempt) {
        if (registerNative()) return;
        if (attempt < 150 && typeof window !== 'undefined') {
            window.setTimeout(function () { registerWhenReady(attempt + 1); }, 100);
        }
    }

    function bootFallback() {
        var root = $('efb-root') || document.body;
        if (root) wire(root);
    }

    if (typeof window !== 'undefined' && typeof document !== 'undefined' && $('efb-root')) {
        if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', bootFallback);
        else bootFallback();
    } else if (typeof window !== 'undefined') {
        registerWhenReady(1);
    }
})();

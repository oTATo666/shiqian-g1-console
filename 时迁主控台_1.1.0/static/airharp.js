/* -*- coding: utf-8 -*-
 * 时迁 · 激光雷达「隔空空气琴」（全息激光结界）
 * 零外部依赖 · WebAudio 五声音阶合成器 + 60fps 全息雷达画布 + 智能扣背景找人 + 可选 G1 双臂指挥联动
 */
(function () {
    'use strict';

    const MIN_R = 0.40;
    const MAX_R = 3.20;
    const SECTORS = 12;
    const FRONT_SECTORS = new Set([0, 1, 2, 9, 10, 11]); // 正前 ±90°

    const SCALES = {
        gong: {
            label: '五声宫调',
            names: ['宫', '商', '角', '徵', '羽'],
            freqs: [261.63, 293.66, 329.63, 392.00, 440.00], // C4 D4 E4 G4 A4
            notes: ['C', 'D', 'E', 'G', 'A'],
        },
        yu: {
            label: '星际羽调',
            names: ['羽', '宫', '商', '角', '徵'],
            freqs: [220.00, 261.63, 293.66, 329.63, 392.00], // A3 C4 D4 E4 G4
            notes: ['A', 'C', 'D', 'E', 'G'],
        },
        major: {
            label: '晴空五声',
            names: ['宫', '商', '角', '徵', '羽'],
            freqs: [349.23, 392.00, 440.00, 523.25, 587.33], // F4 G4 A4 C5 D5
            notes: ['F', 'G', 'A', 'C', 'D'],
        },
    };

    const SECTOR_COLORS = [
        '#22d3ee', '#38bdf8', '#60a5fa', '#818cf8', '#a78bfa', '#c084fc',
        '#e879f9', '#f472b6', '#fb7185', '#fbbf24', '#34d399', '#2dd4bf',
    ];

    function sectorAngleRad(sec) {
        // 扇区 0 = 正前(+x，画布正上方 -PI/2)，逆时针递增
        return -Math.PI / 2 - (sec * 2 * Math.PI) / SECTORS;
    }

    function angleToSector(deg) {
        const norm = ((deg % 360) + 360) % 360;
        return Math.min(SECTORS - 1, Math.floor(norm / 30));
    }

    function rangeToZone(r) {
        if (r < 1.2) return 2;   // 近距：明亮高音
        if (r < 2.2) return 1;   // 中距：温暖中音
        return 0;                // 外圈：共鸣低音
    }

    function noteInfoFor(sector, zone, scaleKey) {
        const sc = SCALES[scaleKey] || SCALES.gong;
        const idx = sector % 5;
        const octMul = zone === 2 ? 2.0 : (zone === 1 ? 1.0 : 0.5);
        const octNum = (scaleKey === 'yu' ? 3 : 4) + (zone === 2 ? 1 : (zone === 0 ? -1 : 0));
        return {
            freq: sc.freqs[idx] * octMul,
            label: `${sc.names[idx]} ${sc.notes[idx]}${octNum}`,
            shortName: sc.names[idx],
        };
    }

    function median(arr) {
        if (!arr.length) return null;
        const s = arr.slice().sort((a, b) => a - b);
        const m = Math.floor(s.length / 2);
        return s.length % 2 ? s[m] : (s[m - 1] + s[m]) * 0.5;
    }

    // ---------------- WebAudio 五声音阶合成器 ----------------
    class AirHarpAudio {
        constructor() {
            this.ctx = null;
            this.master = null;
            this.comp = null;
            this.delay = null;
            this.fb = null;
            this.wet = null;
            this.volume = 0.72;
            this.timbre = 'guzheng';
            this.scaleKey = 'gong';
        }

        ensure() {
            if (!this.ctx) {
                const AC = window.AudioContext || window.webkitAudioContext;
                if (!AC) return false;
                this.ctx = new AC();
                this.comp = this.ctx.createDynamicsCompressor();
                this.comp.threshold.value = -14;
                this.comp.knee.value = 18;
                this.comp.ratio.value = 6;
                this.comp.attack.value = 0.004;
                this.comp.release.value = 0.18;

                this.master = this.ctx.createGain();
                this.master.gain.value = this.volume;

                this.delay = this.ctx.createDelay(1.0);
                this.delay.delayTime.value = 0.27;
                this.fb = this.ctx.createGain();
                this.fb.gain.value = 0.34;
                const damp = this.ctx.createBiquadFilter();
                damp.type = 'lowpass';
                damp.frequency.value = 2800;
                this.wet = this.ctx.createGain();
                this.wet.gain.value = 0.42;

                this.delay.connect(damp);
                damp.connect(this.fb);
                this.fb.connect(this.delay);
                damp.connect(this.wet);
                this.wet.connect(this.comp);

                this.comp.connect(this.master);
                this.master.connect(this.ctx.destination);
            }
            if (this.ctx.state === 'suspended') {
                this.ctx.resume().catch(() => {});
            }
            return true;
        }

        setVolume(pct) {
            this.volume = Math.max(0, Math.min(1, Number(pct || 0) / 100));
            if (this.master && this.ctx) {
                this.master.gain.setTargetAtTime(this.volume, this.ctx.currentTime, 0.03);
            }
        }

        pluck(sector, zone, intensity) {
            if (!this.ensure()) return null;
            const now = this.ctx.currentTime;
            const info = noteInfoFor(sector, zone, this.scaleKey);
            const vel = Math.max(0.18, Math.min(1.0, Number(intensity || 0.7)));
            const f0 = info.freq;

            const env = this.ctx.createGain();
            env.gain.setValueAtTime(0.0001, now);
            const filter = this.ctx.createBiquadFilter();
            filter.type = 'lowpass';

            let dur = 1.9;
            if (this.timbre === 'guzheng') {
                dur = 2.1;
                filter.frequency.setValueAtTime(Math.min(7200, f0 * 9), now);
                filter.frequency.exponentialRampToValueAtTime(Math.max(400, f0 * 1.4), now + 1.2);
                const o1 = this.ctx.createOscillator();
                const o2 = this.ctx.createOscillator();
                const g2 = this.ctx.createGain();
                o1.type = 'triangle';
                o2.type = 'sawtooth';
                o1.frequency.setValueAtTime(f0 * 1.004, now);
                o1.frequency.exponentialRampToValueAtTime(f0, now + 0.06);
                o2.frequency.setValueAtTime(f0 * 2.0, now);
                g2.gain.value = 0.22;
                o1.connect(filter);
                o2.connect(g2);
                g2.connect(filter);
                env.gain.linearRampToValueAtTime(0.42 * vel, now + 0.006);
                env.gain.exponentialRampToValueAtTime(0.0001, now + dur);
                o1.start(now); o2.start(now);
                o1.stop(now + dur + 0.05); o2.stop(now + dur + 0.05);
            } else if (this.timbre === 'chime') {
                dur = 2.6;
                filter.frequency.setValueAtTime(9000, now);
                [1.0, 2.01, 2.98].forEach((mul, idx) => {
                    const osc = this.ctx.createOscillator();
                    const og = this.ctx.createGain();
                    osc.type = 'sine';
                    osc.frequency.setValueAtTime(f0 * mul, now);
                    og.gain.value = idx === 0 ? 0.55 : (idx === 1 ? 0.28 : 0.14);
                    osc.connect(og);
                    og.connect(filter);
                    osc.start(now);
                    osc.stop(now + dur + 0.05);
                });
                env.gain.linearRampToValueAtTime(0.32 * vel, now + 0.004);
                env.gain.exponentialRampToValueAtTime(0.0001, now + dur);
            } else {
                dur = 1.65;
                filter.frequency.setValueAtTime(Math.min(5400, f0 * 6), now);
                filter.frequency.exponentialRampToValueAtTime(Math.max(380, f0 * 1.2), now + 0.9);
                const o1 = this.ctx.createOscillator();
                const o2 = this.ctx.createOscillator();
                const g2 = this.ctx.createGain();
                o1.type = 'sine';
                o2.type = 'triangle';
                o1.frequency.setValueAtTime(f0, now);
                o2.frequency.setValueAtTime(f0 * 2.0, now);
                g2.gain.value = 0.25;
                o1.connect(filter);
                o2.connect(g2);
                g2.connect(filter);
                env.gain.linearRampToValueAtTime(0.45 * vel, now + 0.015);
                env.gain.exponentialRampToValueAtTime(0.0001, now + dur);
                o1.start(now); o2.start(now);
                o1.stop(now + dur + 0.05); o2.stop(now + dur + 0.05);
            }

            filter.connect(env);
            env.connect(this.comp);
            env.connect(this.delay);
            return info;
        }
    }

    // ---------------- 全息激光雷达画布与控制器 ----------------
    class AirHarpStage {
        constructor() {
            this.canvas = null;
            this.ctx = null;
            this.audio = new AirHarpAudio();
            this.running = false;
            this.sourceMode = 'auto';   // auto | mouse | lidar
            this.detectMode = 'bg';     // bg | front | all
            this.audioOut = 'robot';    // robot（默认G1喇叭）| both | pc
            this.robotLink = false;
            this.robotActive = false;

            this._useLegacyLidarApi = false; // 自动兼容未重启 5000 的旧 /api/sensors/lidar
            this._useDirect5011Audio = false; // 自动兼容未重启 5000 的旧版直连 5011 喇叭
            this._lastRobotNoteTs = 0;
            this.lidarApiLabel = '';
            this.lidarOnline = false;
            this.lidarCovCount = 0;
            this.lidarNearestM = null;
            this.sectors = new Array(SECTORS).fill(null);
            this.blindSet = new Set();

            // 静态背景学习（前 6 帧取中位数，过滤静止墙体/家具）
            this.bgSamples = new Array(SECTORS).fill(0).map(() => []);
            this.bgSectors = new Array(SECTORS).fill(null);
            this.bgFrames = 0;
            this.bgReady = false;
            this.activeHumanSectors = new Set();

            this.rafId = 0;
            this.pollTimer = 0;
            this.streamTimer = 0;
            this.scanAngle = -Math.PI / 2;
            this.lastFrameTs = 0;

            this.mouseInside = false;
            this.mouseTarget = { present: false, angleDeg: 0, distM: 1.4 };

            this.target = { present: false, angleDeg: 0, distM: 1.4, sector: 0, zone: 1, energy: 0, source: 'idle' };
            this.lastPluckSector = -1;
            this.lastPluckZone = -1;
            this.lastNoteLabel = '—';
            this.lastPluckTsBySec = new Array(SECTORS).fill(0);

            this.strings = new Array(SECTORS).fill(0).map(() => ({ amp: 0, phase: 0 }));
            this.ripples = [];
            this.sparks = [];
            this.armVis = { lAng: -Math.PI * 0.65, rAng: -Math.PI * 0.35 };
            this.totalPlucks = 0;
        }

        mount() {
            this.canvas = document.getElementById('airharp-canvas');
            if (!this.canvas) return;
            this.ctx = this.canvas.getContext('2d');
            this._bindPointer();
            this._resize();
            window.addEventListener('resize', () => this._resize());
            document.addEventListener('fullscreenchange', () => this._resize());
            this._drawIdle();
        }

        _resize() {
            if (!this.canvas) return;
            const rect = this.canvas.parentElement.getBoundingClientRect();
            const dpr = Math.min(2, window.devicePixelRatio || 1);
            const w = Math.max(320, Math.floor(rect.width));
            const h = Math.max(380, Math.floor(document.fullscreenElement ? window.innerHeight - 90 : Math.min(580, Math.max(420, window.innerHeight - 280))));
            this.canvas.width = w * dpr;
            this.canvas.height = h * dpr;
            this.canvas.style.width = w + 'px';
            this.canvas.style.height = h + 'px';
            if (this.ctx) this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
            this.viewW = w;
            this.viewH = h;
            if (!this.running) this._drawIdle();
        }

        _bindPointer() {
            const onMove = (ev) => {
                if (!this.canvas) return;
                const rect = this.canvas.getBoundingClientRect();
                const cx = rect.width / 2;
                const cy = rect.height / 2;
                const maxPx = Math.min(cx, cy) * 0.86;
                const pt = ev.touches ? ev.touches[0] : ev;
                const dx = pt.clientX - rect.left - cx;
                const dy = pt.clientY - rect.top - cy;
                const rPx = Math.hypot(dx, dy);
                if (rPx < maxPx * 0.14 || rPx > maxPx * 1.06) {
                    this.mouseInside = false;
                    this.mouseTarget.present = false;
                    return;
                }
                const distM = MIN_R + Math.max(0, Math.min(1, rPx / maxPx)) * (MAX_R - MIN_R);
                const angRad = Math.atan2(-dx, -dy);
                const angDeg = (angRad * 180) / Math.PI;
                this.mouseInside = true;
                this.mouseTarget = { present: true, angleDeg: angDeg, distM: Math.max(MIN_R, Math.min(MAX_R, distM)) };
                if (this.running && (this.sourceMode === 'mouse' || (this.sourceMode === 'auto' && !this.lidarOnline))) {
                    this._applyTarget(angDeg, this.mouseTarget.distM, 'mouse');
                }
            };
            const onLeave = () => {
                this.mouseInside = false;
                this.mouseTarget.present = false;
                if (this.sourceMode === 'mouse' || (this.sourceMode === 'auto' && !this.lidarOnline)) {
                    this.target.present = false;
                    this.target.energy *= 0.5;
                    this.lastPluckSector = -1;
                }
            };
            this.canvas.addEventListener('mousemove', onMove);
            this.canvas.addEventListener('mousedown', (e) => { if (this.running) this.audio.ensure(); onMove(e); });
            this.canvas.addEventListener('mouseleave', onLeave);
            this.canvas.addEventListener('touchstart', (e) => { if (this.running) this.audio.ensure(); onMove(e); }, { passive: true });
            this.canvas.addEventListener('touchmove', onMove, { passive: true });
            this.canvas.addEventListener('touchend', onLeave);
        }

        async start() {
            this.audio.ensure();
            this.running = true;
            this._useLegacyLidarApi = false;
            this.recalibrateBg(true);
            this._resize();
            this._updateHUD('结界已激活 · 正在接入雷达/学习空场背景…');
            this._setBtnState(true);
            this.lastFrameTs = performance.now();
            this.rafId = requestAnimationFrame((t) => this._tick(t));
            this._startPolling();
            if (this.robotLink) {
                await this._startRobotLink();
            }
        }

        async stop() {
            this.running = false;
            if (this.rafId) { cancelAnimationFrame(this.rafId); this.rafId = 0; }
            if (this.pollTimer) { clearInterval(this.pollTimer); this.pollTimer = 0; }
            if (this.streamTimer) { clearInterval(this.streamTimer); this.streamTimer = 0; }
            this.target.present = false;
            this.target.energy = 0;
            this.activeHumanSectors.clear();
            this._setBtnState(false);
            if (this.robotActive) {
                await this._stopRobotLink();
            }
            if (this.audioOut === 'robot' || this.audioOut === 'both') {
                this._stopRobotAudio();
            }
            this._updateHUD('已休眠 · 点击「开启激光结界」启动');
            this._drawIdle();
        }

        recalibrateBg(silent) {
            this.bgSamples = new Array(SECTORS).fill(0).map(() => []);
            this.bgSectors = new Array(SECTORS).fill(null);
            this.bgFrames = 0;
            this.bgReady = false;
            this.activeHumanSectors.clear();
            this.lastPluckSector = -1;
            if (!silent) this._updateHUD('正在重新学习静态背景（约 0.6s，请保持无人走动）…');
        }

        setSource(mode) {
            this.sourceMode = mode;
            this._updateHUD(mode === 'mouse' ? '鼠标模拟演奏中（零硬件）' : (mode === 'lidar' ? '强制实机 Mid-360 雷达' : '自动：有雷达用雷达，否则鼠标模拟'));
        }

        setDetectMode(mode) {
            this.detectMode = mode || 'bg';
            this.lastPluckSector = -1;
            this.activeHumanSectors.clear();
            if (this.detectMode === 'bg' && !this.bgReady) {
                this.recalibrateBg(false);
            } else {
                const map = { bg: '智能扣背景找人', front: '仅前方 ±90° 找最近', all: '全向 360° 最近物体' };
                this._updateHUD('找人模式：' + (map[this.detectMode] || this.detectMode));
            }
        }

        setAudioOut(mode) {
            this.audioOut = (mode === 'pc' || mode === 'both') ? mode : 'robot';
            if (this.audioOut === 'pc') {
                this.audio.ensure();
                this._stopRobotAudio();
            }
            const label = { robot: '🤖 G1 机器人喇叭出声', both: '🔊 机器人 + 电脑同响', pc: '💻 仅电脑出声' };
            this._updateHUD('出声方式：' + (label[this.audioOut] || this.audioOut));
        }

        async _sendRobotNote(freq, intensity) {
            const now = performance.now();
            if (now - this._lastRobotNoteTs < 220) return;
            this._lastRobotNoteTs = now;
            const volPct = Number(document.getElementById('airharp-vol-input')?.value ?? 78);
            const gain = Math.max(0.0, Math.min(1.0, (volPct / 100) * (0.55 + 0.45 * Math.min(1, intensity))));
            const body = JSON.stringify({
                freq: Number(freq.toFixed(2)),
                timbre: this.audio.timbre || 'guzheng',
                dur: 0.80,
                gain: Number(gain.toFixed(2)),
            });
            try {
                if (!this._useDirect5011Audio) {
                    const r = await fetch('/api/sensors/airharp/note', {
                        method: 'POST', headers: { 'Content-Type': 'application/json' }, body,
                    });
                    if (r.status === 404) {
                        this._useDirect5011Audio = true;
                    } else {
                        return;
                    }
                }
                await fetch('http://127.0.0.1:5011/airharp/note', {
                    method: 'POST', headers: { 'Content-Type': 'application/json' }, body,
                });
            } catch (e) {}
        }

        async _stopRobotAudio() {
            const url = this._useDirect5011Audio ? 'http://127.0.0.1:5011/airharp/stop' : '/api/sensors/airharp/stop';
            try {
                await fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{}' });
            } catch (e) {}
        }

        setTimbre(t) {
            this.audio.timbre = t;
            this.audio.ensure();
            if (this.running) this._triggerPluck(0, 1, 0.45, 'preview');
        }

        setScale(s) {
            this.audio.scaleKey = s;
            this.audio.ensure();
            if (this.running) this._triggerPluck(2, 1, 0.45, 'preview');
        }

        setVolume(v) {
            this.audio.setVolume(v);
            const el = document.getElementById('airharp-vol-val');
            if (el) el.textContent = Math.round(Number(v || 0)) + '%';
        }

        async setRobotLink(on) {
            this.robotLink = !!on;
            if (!this.running) return;
            if (this.robotLink) {
                await this._startRobotLink();
            } else {
                await this._stopRobotLink();
            }
        }

        toggleFullscreen() {
            const box = document.getElementById('airharp-stage-wrap');
            if (!box) return;
            if (document.fullscreenElement) {
                document.exitFullscreen().catch(() => {});
            } else if (box.requestFullscreen) {
                box.requestFullscreen().catch(() => {});
            }
        }

        async _startRobotLink() {
            const badge = document.getElementById('airharp-robot-status');
            if (badge) badge.textContent = '联动启动中…';
            try {
                const r = await fetch('/api/motion/airharp/start', {
                    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{"dry":false}'
                });
                const d = await r.json();
                if (d && d.ok) {
                    this.robotActive = true;
                    if (badge) badge.textContent = 'G1 双臂联动中（不动腿）';
                    if (this.streamTimer) clearInterval(this.streamTimer);
                    this.streamTimer = setInterval(() => this._pushRobotTarget(), 125);
                } else {
                    this.robotActive = false;
                    this.robotLink = false;
                    const chk = document.getElementById('airharp-robot-toggle');
                    if (chk) chk.checked = false;
                    if (badge) badge.textContent = '未开启：' + ((d && d.msg) || '动作桥未就绪');
                }
            } catch (e) {
                this.robotActive = false;
                this.robotLink = false;
                const chk = document.getElementById('airharp-robot-toggle');
                if (chk) chk.checked = false;
                if (badge) badge.textContent = '未开启：动作桥离线';
            }
        }

        async _stopRobotLink() {
            if (this.streamTimer) { clearInterval(this.streamTimer); this.streamTimer = 0; }
            this.robotActive = false;
            const badge = document.getElementById('airharp-robot-status');
            try {
                await fetch('/api/motion/airharp/stop', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{}' });
            } catch (e) {}
            if (badge) badge.textContent = '未联动（仅大屏+音效）';
        }

        async _pushRobotTarget() {
            if (!this.robotActive) return;
            try {
                await fetch('/api/motion/airharp/target', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify({
                        angle_deg: this.target.angleDeg,
                        dist_m: this.target.distM,
                        energy: this.target.energy,
                        present: this.target.present,
                    }),
                });
            } catch (e) {}
        }

        async _fetchLidarFrame() {
            if (!this._useLegacyLidarApi) {
                const r = await fetch('/api/sensors/lidar/obstacles');
                if (r.status === 404) {
                    this._useLegacyLidarApi = true;
                } else if (r.ok) {
                    const o = await r.json();
                    if (o && o.ok) {
                        this.lidarApiLabel = 'obstacles';
                        return {
                            ageMs: o.frame_age_ms,
                            sectors: o.sectors,
                            blind: o.blind_sectors || [],
                            nearest: o.nearest,
                        };
                    }
                    return null;
                } else {
                    return null;
                }
            }
            // 自动兼容未重启 5000 时的旧接口 /api/sensors/lidar
            const r2 = await fetch('/api/sensors/lidar');
            if (!r2.ok) return null;
            const j = await r2.json();
            const d = (j && j.ok && j.data) ? j.data : null;
            if (!d || !Array.isArray(d.sectors)) return null;
            this.lidarApiLabel = 'lidar/state';
            return {
                ageMs: d.cloud_age_ms,
                sectors: d.sectors,
                blind: d.blind_sectors || [],
                nearest: d.nearest,
            };
        }

        _processBackground(sectors, blindSet) {
            if (this.bgReady) return;
            for (let i = 0; i < SECTORS; i++) {
                if (blindSet.has(i)) continue;
                const d = sectors[i];
                if (typeof d === 'number' && d > 0.25 && d <= 5.5) {
                    this.bgSamples[i].push(d);
                }
            }
            this.bgFrames += 1;
            if (this.bgFrames >= 6) {
                for (let i = 0; i < SECTORS; i++) {
                    this.bgSectors[i] = this.bgSamples[i].length >= 2 ? median(this.bgSamples[i]) : null;
                }
                this.bgReady = true;
                this._updateHUD('背景校准完成 · 走入结界即刻发声！');
            }
        }

        _startPolling() {
            if (this.pollTimer) clearInterval(this.pollTimer);
            const poll = async () => {
                if (!this.running || this.sourceMode === 'mouse') {
                    this.lidarOnline = false;
                    return;
                }
                try {
                    const frame = await this._fetchLidarFrame();
                    if (!frame || frame.ageMs === null || frame.ageMs === undefined || Number(frame.ageMs) >= 2500) {
                        this.lidarOnline = false;
                        return;
                    }
                    this.lidarOnline = true;
                    this.sectors = Array.isArray(frame.sectors) ? frame.sectors : new Array(SECTORS).fill(null);
                    this.blindSet = new Set(frame.blind || []);
                    this.lidarCovCount = SECTORS - this.blindSet.size;
                    this.lidarNearestM = (typeof frame.nearest === 'number') ? frame.nearest : null;

                    if (this.detectMode === 'bg' && !this.bgReady) {
                        this._processBackground(this.sectors, this.blindSet);
                        return;
                    }

                    const detected = new Set();
                    let bestSec = -1;
                    let bestD = Infinity;

                    for (let i = 0; i < SECTORS; i++) {
                        if (this.blindSet.has(i)) continue;
                        const d = this.sectors[i];
                        if (typeof d !== 'number' || d < MIN_R || d > MAX_R) continue;

                        let hit = false;
                        if (this.detectMode === 'front') {
                            hit = FRONT_SECTORS.has(i);
                        } else if (this.detectMode === 'all') {
                            hit = true;
                        } else {
                            // 智能扣背景：比背景近 ≥0.16m，或原本空旷扇区突然有人走入
                            const bg = this.bgSectors[i];
                            hit = (bg === null) || (d < bg - 0.16);
                        }
                        if (hit) {
                            detected.add(i);
                            if (d < bestD) {
                                bestD = d;
                                bestSec = i;
                            }
                        }
                    }

                    this.activeHumanSectors = detected;
                    if (bestSec >= 0) {
                        const rawDeg = bestSec * 30 + 15;
                        const deg = rawDeg <= 180 ? rawDeg : rawDeg - 360;
                        this._applyTarget(deg, bestD, 'lidar');
                    } else if (!this.mouseInside) {
                        this.target.present = false;
                        this.lastPluckSector = -1;
                    }
                } catch (e) {
                    this.lidarOnline = false;
                }
            };
            poll();
            this.pollTimer = setInterval(poll, 100);
        }

        _applyTarget(angleDeg, distM, src) {
            const sec = angleToSector(angleDeg);
            const zone = rangeToZone(distM);
            const changed = sec !== this.lastPluckSector || zone !== this.lastPluckZone;
            const energy = Math.max(0.3, Math.min(1.0, (MAX_R - distM) / (MAX_R - MIN_R) + 0.25));
            this.target = { present: true, angleDeg, distM, sector: sec, zone, energy, source: src };
            if (changed) {
                this._triggerPluck(sec, zone, energy, src);
                this.lastPluckSector = sec;
                this.lastPluckZone = zone;
            }
        }

        _triggerPluck(sec, zone, intensity, src) {
            const now = performance.now();
            if (src !== 'preview' && now - this.lastPluckTsBySec[sec] < 140) return;
            this.lastPluckTsBySec[sec] = now;
            const info = noteInfoFor(sec, zone, this.audio.scaleKey);
            if (this.audioOut === 'pc' || this.audioOut === 'both') {
                this.audio.pluck(sec, zone, intensity);
            }
            if (this.audioOut === 'robot' || this.audioOut === 'both') {
                this._sendRobotNote(info.freq, intensity);
            }
            if (info) this.lastNoteLabel = info.label;
            this.totalPlucks += 1;
            this.strings[sec].amp = 1.0;
            this.strings[sec].phase = 0;

            const col = src === 'lidar' ? '#fbbf24' : SECTOR_COLORS[sec % SECTOR_COLORS.length];
            const cx = this.viewW / 2;
            const cy = this.viewH / 2;
            const maxPx = Math.min(cx, cy) * 0.86;
            const distM = this.target.present ? this.target.distM : 1.4;
            const rPx = ((distM - MIN_R) / (MAX_R - MIN_R)) * (maxPx * 0.82) + maxPx * 0.18;
            const ang = sectorAngleRad(sec);
            const px = cx + Math.cos(ang) * rPx;
            const py = cy + Math.sin(ang) * rPx;

            this.ripples.push({ x: px, y: py, r: 8, maxR: 95 + 60 * intensity, alpha: 0.95, color: col });
            for (let i = 0; i < 8; i++) {
                const sa = Math.random() * Math.PI * 2;
                const sp = 35 + Math.random() * 85;
                this.sparks.push({ x: px, y: py, vx: Math.cos(sa) * sp, vy: Math.sin(sa) * sp, life: 0.85, color: col });
            }
            this._updateTelemetry();
        }

        _setBtnState(on) {
            const startBtn = document.getElementById('airharp-start-btn');
            const stopBtn = document.getElementById('airharp-stop-btn');
            if (startBtn) startBtn.style.display = on ? 'none' : 'inline-flex';
            if (stopBtn) stopBtn.style.display = on ? 'inline-flex' : 'none';
        }

        _updateHUD(msg) {
            const el = document.getElementById('airharp-status-badge');
            if (el) el.textContent = msg;
        }

        _updateTelemetry() {
            const srcEl = document.getElementById('airharp-hud-src');
            const lockEl = document.getElementById('airharp-hud-lock');
            const noteEl = document.getElementById('airharp-hud-note');
            if (srcEl) {
                if (this.lidarOnline && this.sourceMode !== 'mouse') {
                    const bgTag = this.detectMode === 'bg' ? (this.bgReady ? ' · 已扣背景' : ' · 校准中') : (this.detectMode === 'front' ? ' · 仅前方±90°' : ' · 全向360°');
                    srcEl.textContent = `实机 Mid-360 (${this.lidarCovCount}/12扇区${bgTag})`;
                } else {
                    srcEl.textContent = this.running ? '鼠标模拟（移入光环演奏）' : '待机';
                }
            }
            if (lockEl) {
                if (this.target.present) {
                    const prefix = this.target.source === 'lidar' ? '锁定人影 ' : '模拟 ';
                    lockEl.textContent = `${prefix}${this.target.distM.toFixed(2)}m · ${this.target.angleDeg >= 0 ? '+' : ''}${this.target.angleDeg.toFixed(0)}°`;
                } else if (this.lidarOnline && this.lidarNearestM !== null && this.detectMode === 'bg') {
                    lockEl.textContent = `未见新动人（静止背景最近 ${this.lidarNearestM.toFixed(2)}m）`;
                } else {
                    lockEl.textContent = '未检测到目标';
                }
            }
            if (noteEl) {
                const spk = this.audioOut === 'robot' ? '🤖' : (this.audioOut === 'both' ? '🤖+💻' : '💻');
                noteEl.textContent = `${this.lastNoteLabel} ${spk}`;
            }
        }

        _tick(now) {
            if (!this.running) return;
            const dt = Math.min(0.05, Math.max(0.001, (now - this.lastFrameTs) / 1000));
            this.lastFrameTs = now;
            this.scanAngle += dt * 0.95;

            for (let i = 0; i < SECTORS; i++) {
                this.strings[i].amp *= Math.pow(0.08, dt);
                this.strings[i].phase += dt * 42;
            }
            for (let i = this.ripples.length - 1; i >= 0; i--) {
                const rp = this.ripples[i];
                rp.r += dt * 160;
                rp.alpha -= dt * 1.15;
                if (rp.alpha <= 0 || rp.r > rp.maxR) this.ripples.splice(i, 1);
            }
            for (let i = this.sparks.length - 1; i >= 0; i--) {
                const sp = this.sparks[i];
                sp.x += sp.vx * dt;
                sp.y += sp.vy * dt;
                sp.vx *= 0.95;
                sp.vy *= 0.95;
                sp.life -= dt * 1.5;
                if (sp.life <= 0) this.sparks.splice(i, 1);
            }
            if (this.target.present) {
                this.target.energy = Math.max(0.25, this.target.energy * 0.985);
            }
            let tgtL = -Math.PI * 0.72;
            let tgtR = -Math.PI * 0.28;
            if (this.target.present) {
                const aRad = (this.target.angleDeg * Math.PI) / 180;
                if (this.target.angleDeg > 15) {
                    tgtL = -Math.PI / 2 - aRad * 0.85;
                    tgtR = -Math.PI * 0.22;
                } else if (this.target.angleDeg < -15) {
                    tgtR = -Math.PI / 2 - aRad * 0.85;
                    tgtL = -Math.PI * 0.78;
                } else {
                    const spread = 0.55 + 0.45 * this.target.energy;
                    tgtL = -Math.PI / 2 - spread;
                    tgtR = -Math.PI / 2 + spread;
                }
            } else {
                const br = Math.sin(now * 0.002) * 0.08;
                tgtL = -Math.PI * 0.72 - br;
                tgtR = -Math.PI * 0.28 + br;
            }
            this.armVis.lAng += (tgtL - this.armVis.lAng) * Math.min(1, dt * 8);
            this.armVis.rAng += (tgtR - this.armVis.rAng) * Math.min(1, dt * 8);

            this._render(now, true);
            this._updateTelemetry();
            this.rafId = requestAnimationFrame((t) => this._tick(t));
        }

        _drawIdle() {
            if (!this.ctx) return;
            this._render(performance.now(), false);
        }

        _distToPx(dm, maxPx) {
            const clamped = Math.max(MIN_R, Math.min(MAX_R, dm));
            return ((clamped - MIN_R) / (MAX_R - MIN_R)) * (maxPx * 0.82) + maxPx * 0.18;
        }

        _render(now, active) {
            const ctx = this.ctx;
            const w = this.viewW || 800;
            const h = this.viewH || 520;
            const cx = w / 2;
            const cy = h / 2;
            const maxPx = Math.min(cx, cy) * 0.86;

            const bg = ctx.createRadialGradient(cx, cy, 12, cx, cy, Math.max(cx, cy) * 1.1);
            bg.addColorStop(0, active ? '#0b1838' : '#081124');
            bg.addColorStop(0.55, '#050b1a');
            bg.addColorStop(1, '#02050d');
            ctx.fillStyle = bg;
            ctx.fillRect(0, 0, w, h);

            // 距离环 (0.5 / 1.2 / 2.2 / 3.2m)
            [0.5, 1.2, 2.2, 3.2].forEach((dm, i) => {
                const rp = this._distToPx(dm, maxPx);
                ctx.beginPath();
                ctx.arc(cx, cy, rp, 0, Math.PI * 2);
                ctx.strokeStyle = i === 0
                    ? 'rgba(244,63,94,0.42)'
                    : (i === 3 ? 'rgba(34,211,238,0.45)' : 'rgba(56,189,248,0.16)');
                ctx.lineWidth = i === 3 ? 1.8 : 1;
                ctx.setLineDash(i === 0 ? [5, 5] : []);
                ctx.stroke();
                ctx.setLineDash([]);
                ctx.fillStyle = 'rgba(148,163,184,0.62)';
                ctx.font = '11px ui-monospace, monospace';
                ctx.fillText(dm.toFixed(1) + 'm', cx + 6, cy - rp + 13);
            });

            if (active) {
                const grad = ctx.createConicGradient(this.scanAngle, cx, cy);
                grad.addColorStop(0, 'rgba(34,211,238,0.20)');
                grad.addColorStop(0.11, 'rgba(34,211,238,0.0)');
                grad.addColorStop(1, 'rgba(34,211,238,0.0)');
                ctx.beginPath();
                ctx.arc(cx, cy, maxPx, 0, Math.PI * 2);
                ctx.fillStyle = grad;
                ctx.fill();
            }

            // 12 根五声音阶激光琴弦
            const sc = SCALES[this.audio.scaleKey] || SCALES.gong;
            for (let s = 0; s < SECTORS; s++) {
                const ang = sectorAngleRad(s);
                const isHuman = this.activeHumanSectors.has(s);
                const col = isHuman ? '#fbbf24' : SECTOR_COLORS[s % SECTOR_COLORS.length];
                const vib = this.strings[s];
                const r0 = maxPx * 0.18;
                const r1 = maxPx;
                const nx = -Math.sin(ang);
                const ny = Math.cos(ang);

                ctx.save();
                ctx.beginPath();
                const steps = 18;
                for (let k = 0; k <= steps; k++) {
                    const u = k / steps;
                    const rr = r0 + (r1 - r0) * u;
                    const disp = vib.amp > 0.01 ? Math.sin(u * Math.PI) * Math.sin(vib.phase) * vib.amp * 14 : 0;
                    const px = cx + Math.cos(ang) * rr + nx * disp;
                    const py = cy + Math.sin(ang) * rr + ny * disp;
                    if (k === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
                }
                ctx.strokeStyle = col;
                ctx.globalAlpha = (vib.amp > 0.03 || isHuman) ? Math.max(0.65, vib.amp) : (active ? 0.28 : 0.15);
                ctx.lineWidth = (vib.amp > 0.03 || isHuman) ? (1.8 + 2.8 * Math.max(0.35, vib.amp)) : 1.0;
                if (vib.amp > 0.03 || isHuman) {
                    ctx.shadowColor = col;
                    ctx.shadowBlur = 16;
                }
                ctx.stroke();
                ctx.restore();

                const lx = cx + Math.cos(ang) * (maxPx + 18);
                const ly = cy + Math.sin(ang) * (maxPx + 18);
                ctx.fillStyle = (vib.amp > 0.05 || isHuman) ? '#fef3c7' : 'rgba(148,163,184,0.68)';
                ctx.font = (vib.amp > 0.05 || isHuman) ? 'bold 13px sans-serif' : '11px sans-serif';
                ctx.textAlign = 'center';
                ctx.textBaseline = 'middle';
                ctx.fillText(sc.names[s % 5], lx, ly);
            }
            ctx.textAlign = 'start';
            ctx.textBaseline = 'alphabetic';

            // 静态背景参考轮廓（虚线，仅 bg 模式已校准后绘制）
            if (this.lidarOnline && this.sourceMode !== 'mouse' && this.detectMode === 'bg' && this.bgReady) {
                ctx.beginPath();
                for (let i = 0; i < SECTORS; i++) {
                    const d = typeof this.bgSectors[i] === 'number' ? this.bgSectors[i] : MAX_R;
                    const rp = this._distToPx(d, maxPx);
                    const ang = sectorAngleRad(i);
                    const px = cx + Math.cos(ang) * rp;
                    const py = cy + Math.sin(ang) * rp;
                    if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
                }
                ctx.closePath();
                ctx.strokeStyle = 'rgba(148,163,184,0.38)';
                ctx.setLineDash([4, 4]);
                ctx.lineWidth = 1.2;
                ctx.stroke();
                ctx.setLineDash([]);
            }

            // 实机 12 扇区实时轮廓连线
            if (this.lidarOnline && this.sourceMode !== 'mouse') {
                ctx.beginPath();
                for (let i = 0; i < SECTORS; i++) {
                    const d = this.sectors[i];
                    const dd = (typeof d === 'number' && d > 0) ? d : MAX_R;
                    const rp = this._distToPx(dd, maxPx);
                    const ang = sectorAngleRad(i);
                    const px = cx + Math.cos(ang) * rp;
                    const py = cy + Math.sin(ang) * rp;
                    if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
                }
                ctx.closePath();
                ctx.fillStyle = 'rgba(34,211,238,0.08)';
                ctx.strokeStyle = 'rgba(34,211,238,0.55)';
                ctx.lineWidth = 1.6;
                ctx.fill();
                ctx.stroke();

                // 标出每个检测到变化的人影扇区圆点
                this.activeHumanSectors.forEach((si) => {
                    const d = this.sectors[si];
                    if (typeof d !== 'number') return;
                    const rp = this._distToPx(d, maxPx);
                    const ang = sectorAngleRad(si);
                    ctx.beginPath();
                    ctx.arc(cx + Math.cos(ang) * rp, cy + Math.sin(ang) * rp, 6, 0, Math.PI * 2);
                    ctx.fillStyle = '#fbbf24';
                    ctx.fill();
                });
            }

            // 声波涟漪
            for (const rp of this.ripples) {
                ctx.beginPath();
                ctx.arc(rp.x, rp.y, rp.r, 0, Math.PI * 2);
                ctx.strokeStyle = rp.color;
                ctx.globalAlpha = Math.max(0, rp.alpha);
                ctx.lineWidth = 2.2;
                ctx.stroke();
                ctx.globalAlpha = 1;
            }

            // 光粒火花
            for (const sp of this.sparks) {
                ctx.beginPath();
                ctx.arc(sp.x, sp.y, 2.2 + sp.life * 2, 0, Math.PI * 2);
                ctx.fillStyle = sp.color;
                ctx.globalAlpha = Math.max(0, sp.life);
                ctx.fill();
                ctx.globalAlpha = 1;
            }

            // 锁定靶框
            if (active && this.target.present) {
                const rp = this._distToPx(this.target.distM, maxPx);
                const ang = -Math.PI / 2 - (this.target.angleDeg * Math.PI) / 180;
                const tx = cx + Math.cos(ang) * rp;
                const ty = cy + Math.sin(ang) * rp;
                const col = this.target.source === 'lidar' ? '#fbbf24' : SECTOR_COLORS[this.target.sector % SECTOR_COLORS.length];

                ctx.save();
                ctx.strokeStyle = col;
                ctx.shadowColor = col;
                ctx.shadowBlur = 18;
                ctx.lineWidth = 2.4;
                ctx.beginPath();
                ctx.arc(tx, ty, 17 + Math.sin(now * 0.01) * 3, 0, Math.PI * 2);
                ctx.stroke();
                ctx.beginPath();
                ctx.arc(tx, ty, 5, 0, Math.PI * 2);
                ctx.fillStyle = '#fff';
                ctx.fill();
                ctx.restore();

                const tag = `${this.target.source === 'lidar' ? 'PERSON' : 'LOCKED'} · ${this.target.distM.toFixed(2)}m · ${this.lastNoteLabel}`;
                ctx.fillStyle = 'rgba(248,250,252,0.95)';
                ctx.font = 'bold 12px ui-monospace, monospace';
                ctx.fillText(tag, Math.min(w - 205, tx + 22), Math.max(22, ty - 14));
            }

            // 中心 G1 俯视剪影 + 实时挥动指挥双臂
            ctx.save();
            ctx.translate(cx, cy);
            const armLen = Math.max(24, maxPx * 0.16);
            const drawArm = (ang, col) => {
                ctx.beginPath();
                ctx.moveTo(0, 0);
                ctx.lineTo(Math.cos(ang) * armLen, Math.sin(ang) * armLen);
                ctx.strokeStyle = col;
                ctx.lineWidth = 5;
                ctx.lineCap = 'round';
                ctx.shadowColor = col;
                ctx.shadowBlur = active ? 14 : 4;
                ctx.stroke();
                ctx.beginPath();
                ctx.arc(Math.cos(ang) * armLen, Math.sin(ang) * armLen, 4, 0, Math.PI * 2);
                ctx.fillStyle = '#f8fafc';
                ctx.fill();
            };
            drawArm(this.armVis.lAng, '#22d3ee');
            drawArm(this.armVis.rAng, '#a78bfa');

            ctx.beginPath();
            ctx.arc(0, 0, 14, 0, Math.PI * 2);
            ctx.fillStyle = '#0f172a';
            ctx.strokeStyle = active ? '#38bdf8' : '#475569';
            ctx.lineWidth = 2.4;
            ctx.fill();
            ctx.stroke();
            ctx.beginPath();
            ctx.moveTo(0, -19);
            ctx.lineTo(-5, -10);
            ctx.lineTo(5, -10);
            ctx.closePath();
            ctx.fillStyle = '#22d3ee';
            ctx.fill();
            ctx.restore();

            if (!active) {
                ctx.fillStyle = 'rgba(226,232,240,0.82)';
                ctx.font = 'bold 16px sans-serif';
                ctx.textAlign = 'center';
                ctx.fillText('点击上方「开启激光结界」启动全息声光互动', cx, cy + maxPx * 0.42);
                ctx.textAlign = 'start';
            }
        }
    }

    const stage = new AirHarpStage();
    window.AirHarp = stage;

    if (document.readyState === 'loading') {
        document.addEventListener('DOMContentLoaded', () => stage.mount());
    } else {
        stage.mount();
    }
})();
